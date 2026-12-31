// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6739 AFE + Vortex V3 ALSA SoC driver (loudspeaker via GPIO 24 extamp,
 * earpiece via MT6357 Hansdet, microphone via MT6357 AIN0).
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define AUDIO_TOP_CON0		0x0000
#define AFE_DAC_CON0		0x0010
#define AFE_DAC_CON1		0x0014
#define AFE_CONN3		0x002c
#define AFE_CONN4		0x0030
#define AFE_CONN_24BIT		0x006c
#define AFE_CONN9		0x0440
#define AFE_CONN10		0x0444
#define AFE_CONN17		0x0460
#define AFE_CONN18		0x0464
#define PCM2_INTF_CON		0x053c
#define AFE_MEMIF_HD_MODE	0x03f8
#define AFE_MEMIF_HDALIGN	0x03fc
#define AFE_DL1_BASE		0x0040
#define AFE_DL1_CUR		0x0044
#define AFE_DL1_END		0x0048
#define AFE_VUL_BASE		0x0080
#define AFE_VUL_END		0x0088
#define AFE_VUL_CUR		0x008c
#define AFE_ADDA_DL_SRC2_CON0	0x0108
#define AFE_ADDA_DL_SRC2_CON1	0x010c
#define AFE_ADDA_UL_SRC_CON0	0x0114
#define AFE_ADDA_TOP_CON0	0x0120
#define AFE_ADDA_UL_DL_CON0	0x0124
#define AFE_SGEN_CON2		0x01dc
#define AFE_SGEN_CON0		0x01f0
#define AFE_IRQ_MCU_CON1	0x02e4
#define AFE_IRQ_MCU_CNT0	0x0300
#define AFE_IRQ_MCU_CON0	0x03a0
#define AFE_IRQ_MCU_STATUS	0x03a4
#define AFE_IRQ_MCU_CLR		0x03a8
#define AFE_IRQ_MCU_CNT1	0x03ac
#define AFE_IRQ_MCU_EN		0x03b4
#define AFE_ADDA_MTKAIF_CFG0	0x0e00
#define AFE_ADDA_MTKAIF_RX_CFG0	0x0e20
#define AFE_AUD_PAD_TOP_CFG	0x0e40

struct mt6739_vortex_audio {
	struct device *dev;
	struct regmap *regmap;
	struct clk *infra_clk;
	struct clk *audio_26m_clk;
	struct gpio_desc *extamp_gpio;
	struct snd_soc_card card;
	struct snd_pcm_substream *dl1_substream;
	struct snd_pcm_substream *vul_substream;
	int irq;
	spinlock_t trigger_lock;
	bool dl_active;
	bool ul_active;
	unsigned int next_source;
	unsigned int playback_source;
	bool modem_voice;
	unsigned int capture_source;
};

/*
 * Calls: the modem's speech DSP talks PCM over the AFE's PCM2 interface (vendor MODEM_1 uses PCM2_INTF_CON),
 * slave, async FIFO, mode B, 16-bit, at 16 kHz (the rate the phone asks for in speech on). Vendor
 * mtk-soc-pcm-voice-md1.c: modem in (I14) to the DAC (O03, O04), ADC (I03, I04) to modem out (O17, O18). The ADDA
 * paths themselves run while a DL1 playback and a VUL capture stream at 16 kHz are open, which also power the codec.
 */
#define PCM2_VOICE_16K		(BIT(6) | (1 << 3) | (3 << 1))

static int mt6739_voice_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct mt6739_vortex_audio *aud = snd_soc_card_get_drvdata(card);

	value->value.integer.value[0] = READ_ONCE(aud->modem_voice);
	return 0;
}

static void mt6739_afe_enable(struct mt6739_vortex_audio *aud)
{
	bool on = aud->dl_active || aud->ul_active || aud->modem_voice;

	/* Shared AFE and ADDA stay enabled until every user has stopped. */
	regmap_update_bits(aud->regmap, AFE_DAC_CON0, BIT(0), on ? BIT(0) : 0);
	regmap_update_bits(aud->regmap, AFE_ADDA_UL_DL_CON0, BIT(0), on ? BIT(0) : 0);
}

static int mt6739_voice_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct mt6739_vortex_audio *aud = snd_soc_card_get_drvdata(card);
	bool on = value->value.integer.value[0];
	unsigned long flags;
	int ret;

	if (on == READ_ONCE(aud->modem_voice))
		return 0;
	if (on) {
		ret = pm_runtime_resume_and_get(aud->dev);
		if (ret < 0)
			return ret;
	}
	spin_lock_irqsave(&aud->trigger_lock, flags);
	aud->modem_voice = on;
	regmap_update_bits(aud->regmap, AFE_CONN3, BIT(14), on ? BIT(14) : 0);
	regmap_update_bits(aud->regmap, AFE_CONN4, BIT(14), on ? BIT(14) : 0);
	regmap_update_bits(aud->regmap, AFE_CONN17, BIT(3), on ? BIT(3) : 0);
	regmap_update_bits(aud->regmap, AFE_CONN18, BIT(4), on ? BIT(4) : 0);
	if (on) {
		regmap_write(aud->regmap, PCM2_INTF_CON, PCM2_VOICE_16K);
		regmap_update_bits(aud->regmap, PCM2_INTF_CON, BIT(0), BIT(0));
	} else {
		regmap_write(aud->regmap, PCM2_INTF_CON, 0);
	}
	mt6739_afe_enable(aud);
	spin_unlock_irqrestore(&aud->trigger_lock, flags);
	if (!on)
		pm_runtime_put_sync(aud->dev);
	dev_info(aud->dev, "modem voice %s\n", on ? "on" : "off");
	return 1;
}

/* What the VUL capture records: the microphone (ADC, I03/I04) or the modem's downlink (I14, the far end of a call) */
static const char * const mt6739_capture_text[] = { "ADC", "Modem Downlink" };
static SOC_ENUM_SINGLE_EXT_DECL(mt6739_capture_enum, mt6739_capture_text);

static int mt6739_capture_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct mt6739_vortex_audio *aud = snd_soc_card_get_drvdata(card);

	value->value.enumerated.item[0] = READ_ONCE(aud->capture_source);
	return 0;
}

static int mt6739_capture_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct mt6739_vortex_audio *aud = snd_soc_card_get_drvdata(card);
	unsigned int source = value->value.enumerated.item[0];

	if (source >= ARRAY_SIZE(mt6739_capture_text))
		return -EINVAL;
	if (source == READ_ONCE(aud->capture_source))
		return 0;
	WRITE_ONCE(aud->capture_source, source);
	return 1;
}

/* Vendor mt6739-sound.c:set_chip_sine_gen_enable(): protocol-independent
 * injection at I05/I06 or directly at O03/O04. Selected for the next stream;
 * STOP always disables the generator, including timeout-driven PCM teardown.
 */
static const char * const mt6739_source_text[] = {
	"PCM", "AFE Sine I05 I06", "AFE Sine O03 O04",
};
static SOC_ENUM_SINGLE_EXT_DECL(mt6739_source_enum, mt6739_source_text);

static int mt6739_source_get(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct mt6739_vortex_audio *aud = snd_soc_card_get_drvdata(card);

	value->value.enumerated.item[0] = READ_ONCE(aud->next_source);
	return 0;
}

static int mt6739_source_put(struct snd_kcontrol *kcontrol,
			    struct snd_ctl_elem_value *value)
{
	struct snd_soc_card *card = snd_kcontrol_chip(kcontrol);
	struct mt6739_vortex_audio *aud = snd_soc_card_get_drvdata(card);
	unsigned int source = value->value.enumerated.item[0];

	if (source >= ARRAY_SIZE(mt6739_source_text))
		return -EINVAL;
	if (source == READ_ONCE(aud->next_source))
		return 0;
	WRITE_ONCE(aud->next_source, source);
	return 1;
}

static void mt6739_dl_snapshot(struct mt6739_vortex_audio *aud,
			       const char *phase)
{
	unsigned int left = 0, right = 0, src = 0, sgen = 0;

	regmap_read(aud->regmap, AFE_CONN3, &left);
	regmap_read(aud->regmap, AFE_CONN4, &right);
	regmap_read(aud->regmap, AFE_ADDA_DL_SRC2_CON0, &src);
	regmap_read(aud->regmap, AFE_SGEN_CON0, &sgen);
	dev_info(aud->dev, "%s: CONN3=%#x CONN4=%#x DL_SRC=%#x SGEN=%#x source=%u\n",
		 phase, left, right, src, sgen, aud->playback_source);
}

static const struct regmap_config mt6739_afe_regmap_cfg = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = 0x0ffc,
};

static const struct snd_pcm_hardware mt6739_pcm_hw = {
	.info = SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE,
	.rates = SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_44100 |
		 SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_8000,
	.rate_min = 8000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = 64 * 1024,
	.period_bytes_min = 1024,
	.period_bytes_max = 16 * 1024,
	.periods_min = 2,
	.periods_max = 16,
};

static int mt6739_rate_to_mode(unsigned int rate)
{
	switch (rate) {
	case 8000:  return 0;
	case 16000: return 4;
	case 44100: return 9;
	case 48000:
	default:    return 10;
	}
}

static irqreturn_t mt6739_afe_irq(int irq, void *dev_id)
{
	struct mt6739_vortex_audio *aud = dev_id;
	unsigned int status = 0;

	regmap_read(aud->regmap, AFE_IRQ_MCU_STATUS, &status);
	if (!status)
		return IRQ_NONE;

	regmap_write(aud->regmap, AFE_IRQ_MCU_CLR, status & 0xff);

	if ((status & BIT(0)) && aud->dl1_substream)
		snd_pcm_period_elapsed(aud->dl1_substream);
	if ((status & BIT(1)) && aud->vul_substream)
		snd_pcm_period_elapsed(aud->vul_substream);

	return IRQ_HANDLED;
}

static inline struct mt6739_vortex_audio *
mt6739_comp_to_aud(struct snd_soc_component *comp)
{
	struct snd_soc_card *card = dev_get_drvdata(comp->dev);

	return snd_soc_card_get_drvdata(card);
}

static int mt6739_pcm_open(struct snd_soc_component *comp,
			   struct snd_pcm_substream *substream)
{
	struct mt6739_vortex_audio *aud = mt6739_comp_to_aud(comp);
	int ret;

	ret = pm_runtime_resume_and_get(aud->dev);
	if (ret < 0)
		return ret;

	snd_soc_set_runtime_hwparams(substream, &mt6739_pcm_hw);
	/* ADDA uplink supports 8/16/48 kHz among this driver's rates. */
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		substream->runtime->hw.rates &= ~SNDRV_PCM_RATE_44100;
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		aud->dl1_substream = substream;
	else
		aud->vul_substream = substream;
	return 0;
}

static int mt6739_pcm_close(struct snd_soc_component *comp,
			    struct snd_pcm_substream *substream)
{
	struct mt6739_vortex_audio *aud = mt6739_comp_to_aud(comp);

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		aud->dl1_substream = NULL;
	else
		aud->vul_substream = NULL;
	pm_runtime_put_sync(aud->dev);
	return 0;
}

static int mt6739_pcm_hw_params(struct snd_soc_component *comp,
				struct snd_pcm_substream *substream,
				struct snd_pcm_hw_params *params)
{
	struct mt6739_vortex_audio *aud = mt6739_comp_to_aud(comp);
	struct snd_pcm_runtime *rt = substream->runtime;
	u32 base, end;

	base = (u32)rt->dma_addr;
	end = base + params_buffer_bytes(params) - 1;

	/* Vendor AudDrv_Bus_Init expects bit 14 (APB3_SEL) set. Clearing
	 * the complete register selects the wrong interconnect register bus.
	 * Keep that selector, enable vendor audio sys DCM, and ungate clocks.
	 */
	regmap_write(aud->regmap, AUDIO_TOP_CON0, BIT(29) | BIT(14));

	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		u32 rmode = mt6739_rate_to_mode(params_rate(params));
		u32 dl_src_mode = (params_rate(params) == 48000) ? 8 :
				  (params_rate(params) == 44100) ? 7 :
				  (params_rate(params) == 16000) ? 3 : 0;
		u32 dl_src0 = (dl_src_mode << 28) | (0x03 << 24) |
			      (0x03 << 11) | (0x01 << 1);

		regmap_write(aud->regmap, AFE_DL1_BASE, base);
		regmap_write(aud->regmap, AFE_DL1_END, end);
		regmap_update_bits(aud->regmap, AFE_DAC_CON1, 0xf, rmode);
		regmap_update_bits(aud->regmap, AFE_IRQ_MCU_CON1, 0xf, rmode);
		regmap_write(aud->regmap, AFE_IRQ_MCU_CNT0,
			     params_period_size(params));
		regmap_update_bits(aud->regmap, AFE_DAC_CON1, BIT(21),
				   params_channels(params) == 1 ? BIT(21) : 0);
		regmap_update_bits(aud->regmap, AFE_MEMIF_HD_MODE, 0x3, 0);
		regmap_update_bits(aud->regmap, AFE_MEMIF_HDALIGN, BIT(0), 0);
		regmap_update_bits(aud->regmap, AFE_CONN_24BIT, BIT(3) | BIT(4), 0);
		/* ADDA DL SRC2, -0.3 dB gain, and MTKAIF TX pad FIFO. */
		regmap_write(aud->regmap, AFE_ADDA_TOP_CON0, 0);
		regmap_write(aud->regmap, AFE_ADDA_DL_SRC2_CON0, dl_src0);
		regmap_write(aud->regmap, AFE_ADDA_DL_SRC2_CON1, 0xf74f0000);
		regmap_write(aud->regmap, AFE_AUD_PAD_TOP_CFG, 0x31);
		regmap_write(aud->regmap, AFE_ADDA_MTKAIF_CFG0, 0x0);
		regmap_update_bits(aud->regmap, AFE_ADDA_MTKAIF_RX_CFG0, 0x1, 0x0);
		aud->playback_source = READ_ONCE(aud->next_source);
		regmap_write(aud->regmap, AFE_SGEN_CON0, 0);
		regmap_update_bits(aud->regmap, AFE_SGEN_CON2, 0x3f, 0x3f);
		/* Vendor mConnectionReg[O03/O04], input bit I05/I06. */
		regmap_update_bits(aud->regmap, AFE_CONN3, BIT(5), BIT(5));
		regmap_update_bits(aud->regmap, AFE_CONN4, BIT(6), BIT(6));
		mt6739_dl_snapshot(aud, "hw_params");
		dev_info(aud->dev, "DL1 hw_params: base=%#x end=%#x rate=%u period=%u\n",
			 base, end, params_rate(params), params_period_size(params));
	} else {
		u32 rmode = mt6739_rate_to_mode(params_rate(params));

		regmap_write(aud->regmap, AFE_VUL_BASE, base);
		regmap_write(aud->regmap, AFE_VUL_END, end);
		regmap_update_bits(aud->regmap, AFE_DAC_CON1, 0xf << 16,
				   rmode << 16);
		regmap_update_bits(aud->regmap, AFE_IRQ_MCU_CON1, 0xf << 4,
				   rmode << 4);
		regmap_write(aud->regmap, AFE_IRQ_MCU_CNT1,
			     params_period_size(params));
		/* Vendor set_chip_adc_in(), SetAdcToVul(), S16 memory format. */
		regmap_update_bits(aud->regmap, AFE_DAC_CON1, BIT(27) | BIT(28),
				   params_channels(params) == 1 ? BIT(27) : 0);
		regmap_update_bits(aud->regmap, AFE_MEMIF_HD_MODE, 0x3 << 10, 0);
		regmap_update_bits(aud->regmap, AFE_MEMIF_HDALIGN, BIT(5), 0);
		regmap_write(aud->regmap, AFE_AUD_PAD_TOP_CFG, 0x31);
		regmap_write(aud->regmap, AFE_ADDA_MTKAIF_CFG0, 0);
		regmap_update_bits(aud->regmap, AFE_ADDA_TOP_CON0, BIT(0), 0);
		regmap_write(aud->regmap, AFE_ADDA_UL_SRC_CON0,
			     (params_rate(params) == 48000 ? 3 :
			      params_rate(params) == 16000 ? 1 : 0) << 17);
		regmap_update_bits(aud->regmap, AFE_ADDA_MTKAIF_RX_CFG0, BIT(0), 0);
		regmap_update_bits(aud->regmap, AFE_CONN_24BIT, BIT(9) | BIT(10), 0);
		if (READ_ONCE(aud->capture_source)) {
			regmap_update_bits(aud->regmap, AFE_CONN9, BIT(3) | BIT(14), BIT(14));
			regmap_update_bits(aud->regmap, AFE_CONN10, BIT(4) | BIT(14), BIT(14));
		} else {
			regmap_update_bits(aud->regmap, AFE_CONN9, BIT(3) | BIT(14), BIT(3));
			regmap_update_bits(aud->regmap, AFE_CONN10, BIT(4) | BIT(14), BIT(4));
		}
	}
	return 0;
}

static int mt6739_pcm_trigger(struct snd_soc_component *comp,
			      struct snd_pcm_substream *substream, int cmd)
{
	struct mt6739_vortex_audio *aud = mt6739_comp_to_aud(comp);
	bool start;
	unsigned long flags;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		start = true;
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		start = false;
		break;
	default:
		return -EINVAL;
	}

	spin_lock_irqsave(&aud->trigger_lock, flags);
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) {
		/* Exact vendor tone setup; codec DAC Mux must stay Normal Path. */
		regmap_write(aud->regmap, AFE_SGEN_CON0,
			     start && aud->playback_source ? 0x04ac2ac1 : 0);
		regmap_update_bits(aud->regmap, AFE_SGEN_CON2, 0x3f,
				   !start ? 0x3f :
				   aud->playback_source == 1 ? 0x03 :
				   aud->playback_source == 2 ? 0x22 : 0x3f);
		regmap_update_bits(aud->regmap, AFE_ADDA_DL_SRC2_CON0,
				   BIT(0), start ? BIT(0) : 0);
		aud->dl_active = start;
		regmap_update_bits(aud->regmap, AFE_DAC_CON0,
				   BIT(1), start ? BIT(1) : 0);
		regmap_update_bits(aud->regmap, AFE_IRQ_MCU_EN,
				   BIT(0), start ? BIT(0) : 0);
		regmap_update_bits(aud->regmap, AFE_IRQ_MCU_CON0,
				   BIT(0), start ? BIT(0) : 0);
		if (start) {
			int left_ret, right_ret;

			mt6739_dl_snapshot(aud, "start-before-route");
			/* Retry with AFE and ADDA clocks running: distinguish an
			 * unclocked setup write from a register-layout mismatch.
			 */
			left_ret = regmap_update_bits(aud->regmap, AFE_CONN3,
						     BIT(5), BIT(5));
			right_ret = regmap_update_bits(aud->regmap, AFE_CONN4,
						      BIT(6), BIT(6));
			dev_info(aud->dev, "route write results: left=%d right=%d\n",
				 left_ret, right_ret);
			mt6739_dl_snapshot(aud, "start-after-route");
		}
	} else {
		aud->ul_active = start;
		regmap_update_bits(aud->regmap, AFE_ADDA_UL_SRC_CON0,
				   BIT(0), start ? BIT(0) : 0);
		regmap_update_bits(aud->regmap, AFE_DAC_CON0,
				   BIT(3), start ? BIT(3) : 0);
		regmap_update_bits(aud->regmap, AFE_IRQ_MCU_EN,
				   BIT(1), start ? BIT(1) : 0);
		regmap_update_bits(aud->regmap, AFE_IRQ_MCU_CON0,
				   BIT(1), start ? BIT(1) : 0);
	}
	mt6739_afe_enable(aud);
	spin_unlock_irqrestore(&aud->trigger_lock, flags);
	return 0;
}

static snd_pcm_uframes_t mt6739_pcm_pointer(struct snd_soc_component *comp,
					    struct snd_pcm_substream *substream)
{
	struct mt6739_vortex_audio *aud = mt6739_comp_to_aud(comp);
	struct snd_pcm_runtime *rt = substream->runtime;
	unsigned int cur = 0;
	u32 base = (u32)rt->dma_addr;
	u32 reg = (substream->stream == SNDRV_PCM_STREAM_PLAYBACK) ?
		  AFE_DL1_CUR : AFE_VUL_CUR;

	regmap_read(aud->regmap, reg, &cur);
	if (cur < base)
		return 0;
	return bytes_to_frames(rt, (cur - base) % snd_pcm_lib_buffer_bytes(substream));
}

static int mt6739_pcm_new(struct snd_soc_component *comp,
			  struct snd_soc_pcm_runtime *rtd)
{
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV,
				       comp->dev, 32 * 1024, 64 * 1024);
	return 0;
}

static const struct snd_soc_component_driver mt6739_afe_comp = {
	.name		= "mt6739-afe",
	.open		= mt6739_pcm_open,
	.close		= mt6739_pcm_close,
	.hw_params	= mt6739_pcm_hw_params,
	.trigger	= mt6739_pcm_trigger,
	.pointer	= mt6739_pcm_pointer,
	.pcm_construct	= mt6739_pcm_new,
};

static struct snd_soc_dai_driver mt6739_afe_dai = {
	.name = "mt6739-afe-aif",
	.playback = {
		.stream_name = "DL1 Playback",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
	.capture = {
		.stream_name = "VUL Capture",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE,
	},
};

/*
 * The DAC and the line output come up in the same DAPM run as the amplifier,
 * right before it: a line output is not powered for its own sake once it leads
 * to a speaker. Started at once, the amplifier plays the line output's way to
 * its resting level, a pop. The other way round it is off first, and quiet by
 * the time the line output goes. Settable for tests:
 * /sys/module/mt6739_vortex_audio/parameters/.
 */
static unsigned int extamp_settle_ms = 50;
module_param(extamp_settle_ms, uint, 0644);
MODULE_PARM_DESC(extamp_settle_ms, "Line output settling before the amplifier starts, ms");

static int vortex_extamp_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_card *card = w->dapm->card;
	struct mt6739_vortex_audio *aud = snd_soc_card_get_drvdata(card);

	if (!aud->extamp_gpio)
		return 0;

	if (SND_SOC_DAPM_EVENT_ON(event)) {
		msleep(min(extamp_settle_ms, 1000U));
		gpiod_set_value_cansleep(aud->extamp_gpio, 1);
		usleep_range(5000, 6000);
	} else {
		gpiod_set_value_cansleep(aud->extamp_gpio, 0);
		usleep_range(1000, 2000);
	}
	return 0;
}

static const struct snd_soc_dapm_widget vortex_dapm_widgets[] = {
	SND_SOC_DAPM_SPK("Speaker", vortex_extamp_event),
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_MIC("Mic", NULL),
};

static const struct snd_soc_dapm_route vortex_dapm_routes[] = {
	{ "Speaker", NULL, "Line out" },
	{ "Earpiece", NULL, "Hansdet" },
	{ "AIN0", NULL, "Mic" },
};

static const struct snd_kcontrol_new vortex_controls[] = {
	SOC_ENUM_EXT("AFE Next Playback Source", mt6739_source_enum,
		     mt6739_source_get, mt6739_source_put),
	SOC_SINGLE_BOOL_EXT("Modem Voice Switch", 0, mt6739_voice_get, mt6739_voice_put),
	SOC_ENUM_EXT("VUL Capture Source", mt6739_capture_enum,
		     mt6739_capture_get, mt6739_capture_put),
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Earpiece"),
	SOC_DAPM_PIN_SWITCH("Mic"),
};

SND_SOC_DAILINK_DEFS(primary,
	DAILINK_COMP_ARRAY(COMP_CPU("mt6739-afe-aif")),
	DAILINK_COMP_ARRAY(COMP_CODEC("mt6357-sound", "mt6357-snd-codec-aif1")),
	DAILINK_COMP_ARRAY(COMP_PLATFORM("11220000.audio")));

static struct snd_soc_dai_link vortex_dai_links[] = {
	{
		.name = "MT6739-MT6357",
		.stream_name = "Vortex Audio",
		.dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_CBC_CFC,
		SND_SOC_DAILINK_REG(primary),
	},
};

static int mt6739_audio_runtime_resume(struct device *dev)
{
	struct snd_soc_card *card = dev_get_drvdata(dev);
	struct mt6739_vortex_audio *aud = snd_soc_card_get_drvdata(card);
	int ret;

	ret = clk_prepare_enable(aud->infra_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(aud->audio_26m_clk);
	if (ret) {
		clk_disable_unprepare(aud->infra_clk);
		return ret;
	}

	/* Preserve APB3_SEL (bit 14), enable audio sys DCM (bit 29), clear PDN bits. */
	regmap_update_bits(aud->regmap, AUDIO_TOP_CON0,
			   BIT(29) | BIT(26) | BIT(25) | BIT(24) | BIT(14) | BIT(2),
			   BIT(29) | BIT(14));
	return 0;
}

static int mt6739_audio_runtime_suspend(struct device *dev)
{
	struct snd_soc_card *card = dev_get_drvdata(dev);
	struct mt6739_vortex_audio *aud = snd_soc_card_get_drvdata(card);

	/* Gate AFE/DAC/ADC internal clocks while preserving APB3_SEL (bit 14). */
	regmap_update_bits(aud->regmap, AUDIO_TOP_CON0,
			   BIT(26) | BIT(25) | BIT(24) | BIT(14) | BIT(2),
			   BIT(26) | BIT(25) | BIT(24) | BIT(14) | BIT(2));

	clk_disable_unprepare(aud->audio_26m_clk);
	clk_disable_unprepare(aud->infra_clk);
	return 0;
}

static const struct dev_pm_ops mt6739_vortex_audio_pm_ops = {
	SET_RUNTIME_PM_OPS(mt6739_audio_runtime_suspend,
			   mt6739_audio_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
};

static int mt6739_vortex_audio_probe(struct platform_device *pdev)
{
	struct mt6739_vortex_audio *aud;
	void __iomem *base;
	int ret;

	aud = devm_kzalloc(&pdev->dev, sizeof(*aud), GFP_KERNEL);
	if (!aud)
		return -ENOMEM;
	aud->dev = &pdev->dev;
	spin_lock_init(&aud->trigger_lock);

	aud->infra_clk = devm_clk_get_optional(&pdev->dev, "infra_audio");
	if (IS_ERR(aud->infra_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(aud->infra_clk),
				     "Failed to get infra_audio clock\n");

	aud->audio_26m_clk = devm_clk_get_optional(&pdev->dev, "audio_26m");
	if (IS_ERR(aud->audio_26m_clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(aud->audio_26m_clk),
				     "Failed to get audio_26m clock\n");

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	aud->regmap = devm_regmap_init_mmio(&pdev->dev, base,
					    &mt6739_afe_regmap_cfg);
	if (IS_ERR(aud->regmap))
		return PTR_ERR(aud->regmap);

	aud->extamp_gpio = devm_gpiod_get_optional(&pdev->dev, "extamp",
						   GPIOD_OUT_LOW);
	if (IS_ERR(aud->extamp_gpio))
		return dev_err_probe(&pdev->dev, PTR_ERR(aud->extamp_gpio),
				     "Failed to get extamp GPIO\n");

	aud->irq = platform_get_irq(pdev, 0);
	if (aud->irq < 0)
		return aud->irq;

	ret = devm_request_irq(&pdev->dev, aud->irq, mt6739_afe_irq,
			       0, "mt6739-afe", aud);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	platform_set_drvdata(pdev, aud);

	ret = devm_snd_soc_register_component(&pdev->dev, &mt6739_afe_comp,
					      &mt6739_afe_dai, 1);
	if (ret)
		return ret;

	aud->card.dev = &pdev->dev;
	aud->card.name = "vortex-v3-audio";
	aud->card.owner = THIS_MODULE;
	aud->card.dai_link = vortex_dai_links;
	aud->card.num_links = ARRAY_SIZE(vortex_dai_links);
	aud->card.dapm_widgets = vortex_dapm_widgets;
	aud->card.num_dapm_widgets = ARRAY_SIZE(vortex_dapm_widgets);
	aud->card.dapm_routes = vortex_dapm_routes;
	aud->card.num_dapm_routes = ARRAY_SIZE(vortex_dapm_routes);
	aud->card.controls = vortex_controls;
	aud->card.num_controls = ARRAY_SIZE(vortex_controls);
	snd_soc_card_set_drvdata(&aud->card, aud);

	ret = devm_snd_soc_register_card(&pdev->dev, &aud->card);
	if (ret)
		return dev_err_probe(&pdev->dev, ret,
				     "Failed to register Vortex V3 sound card\n");

	ret = devm_pm_runtime_enable(&pdev->dev);
	if (ret)
		return ret;

	dev_info(&pdev->dev, "Vortex V3 ALSA sound card registered (extamp=%s)\n",
		 aud->extamp_gpio ? "gpio24" : "none");
	return 0;
}

static const struct of_device_id mt6739_vortex_audio_of_match[] = {
	{ .compatible = "mediatek,mt6739-vortex-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6739_vortex_audio_of_match);

static struct platform_driver mt6739_vortex_audio_driver = {
	.driver = {
		.name = "mt6739-vortex-audio",
		.of_match_table = mt6739_vortex_audio_of_match,
		.pm = &mt6739_vortex_audio_pm_ops,
	},
	.probe = mt6739_vortex_audio_probe,
};
module_platform_driver(mt6739_vortex_audio_driver);

MODULE_DESCRIPTION("MT6739 AFE + Vortex V3 ALSA SoC driver");
MODULE_LICENSE("GPL");
