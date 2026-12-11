// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Tildeguy (tildeguy@mainlining.org)
 */

#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/regmap.h>
#include <linux/gpio/consumer.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/reset.h>
#include <linux/workqueue.h>

#define USB_AHBIF_CTRL0 0
#define USB_AHBIF_CTRL2 0x08
#define USB_AHBIF_CTRL3 0x0C

/*
 * BC1.2 block of the USB OTG AHB interface (vendor 4.4 drivers/usb/susb/hisi_usb_otg_type.h,
 * struct usb_ahbif_registers; sequence from dwc_otg_hicommon.c detect_charger_type()). While
 * BC_CTRL3.bc_mode = 1 the PHY's UTMI controls come from BC_CTRL4, not from the controller.
 */
#define USB_AHBIF_BC_CTRL3	0x24
#define USB_AHBIF_BC_CTRL4	0x28
#define USB_AHBIF_BC_CTRL5	0x2c
#define USB_AHBIF_BC_STS2	0x44
#define BC_CTRL3_BC_MODE	BIT(0)
#define BC_CTRL4_DMPULLDOWN	BIT(9)
#define BC_CTRL4_SUSPENDM	BIT(10)
#define BC_CTRL5_CHRG_SEL	BIT(1)	/* 0: VDP_SRC on D+, sense D- (primary); 1: the reverse */
#define BC_CTRL5_VDAT_SRC_EN	BIT(2)
#define BC_CTRL5_VDAT_DET_EN	BIT(3)
#define BC_CTRL5_DCD_EN		BIT(4)
#define BC_CTRL5_DET		(BC_CTRL5_CHRG_SEL | BC_CTRL5_VDAT_SRC_EN | BC_CTRL5_VDAT_DET_EN)
#define BC_STS2_FS_VPLUS	BIT(2)
#define BC_STS2_CHG_DET		BIT(4)

/* VBUS: Hi6555V100 PMIC STATUS0 bit 1 (stock DT hisilicon,hisi-pmic-vbus = <0x06 0x01>) */
#define PMIC_STATUS0		(0x06 << 2)
#define PMIC_STATUS0_VBUS	BIT(1)
#define BC12_POLL_MS		500

#define BIT_AHBIF_CTRL0_IDSEL (3<<4)
#define BIT_AHBIF_CTRL0_IDSEL_LOW (1<<4)
#define BIT_AHBIF_CTRL0_ID (1<<6)
#define BIT_AHBIF_CTRL0_ACAENB_SEL (1<<2)
#define BIT_AHBIF_CTRL0_ACAENB (1<<3)

#define BIT_AHBIF_CTRL2_VBUSVALIDEXT (1<<2)
#define BIT_AHBIF_CTRL2_VBUSVLDEXTSEL (1<<3)

#define PCTRL_PERI_CTRL24	0x64
#define BIT_PCTRL_ABB_MUX_MASK (7<<24)
#define BIT_PCTRL_ABB_MUX (5<<24)

#define PMU_ABB_192_OFFSET	0x43c

struct hi6250_priv {
	struct device *dev;
	enum phy_mode mode;
	struct reset_control *rst_hclk;
	struct reset_control *rst_ahbif;
	struct reset_control *rst_phy;
	struct reset_control *rst_phy_clk;
	struct reset_control *rst_phy_hclk;
	struct regmap *pctrl;
	struct regmap *ahbif;
	struct gpio_desc *mode_gpio;
	unsigned int eyepattern;
	unsigned int host_eyepattern;

	/* BC1.2 charger detection ("hisilicon,bc12-charger-detect") */
	struct regmap *pmu;
	struct power_supply *psy;
	struct delayed_work bc_work;
	struct mutex lock;		/* powered, BC registers, vbus/bc_* */
	bool powered;			/* between power_on and power_off: ahbif clocked */
	bool vbus, vbus_seen, bc_done, bc_note;
	enum power_supply_usb_type bc_type;
	bool bc_dcd_timeout;
};

static int hi6250_phy_power_on(struct hi6250_priv *priv)
{
	struct regmap *pctrl = priv->pctrl; /* pctrl regmap */
	struct regmap *ahbif = priv->ahbif; /* usb ahbif base regmap */
	u32 val, mask;
	int ret;

/* TODO: remove this stinkiness */
	bool is_host_mode = priv->mode == PHY_MODE_USB_HOST;

	/* configure abb clock with pctrl */
	mask = BIT_PCTRL_ABB_MUX_MASK;
	val = BIT_PCTRL_ABB_MUX;
	ret = regmap_update_bits(pctrl, PCTRL_PERI_CTRL24, mask, val);
	if (ret) goto out;

	/* set gpio_21[2] = is_host_mode, 0:device mode, 1:host mode */
	gpiod_set_value(priv->mode_gpio, is_host_mode);
	
	ret = reset_control_assert(priv->rst_hclk);
	if (ret) goto out;
	udelay(100);

	/* unreset usb ahbif */
	ret = reset_control_deassert(priv->rst_ahbif);
	if (ret) goto out;
	udelay(100);

	val = (is_host_mode ? 0 : BIT_AHBIF_CTRL0_ID)
	      | BIT_AHBIF_CTRL0_ACAENB_SEL
				| BIT_AHBIF_CTRL0_IDSEL_LOW;
	mask = BIT_AHBIF_CTRL0_IDSEL |
	       BIT_AHBIF_CTRL0_ID |
	       BIT_AHBIF_CTRL0_ACAENB_SEL |
	       BIT_AHBIF_CTRL0_ACAENB;
	ret = regmap_update_bits(ahbif, USB_AHBIF_CTRL0, mask, val);
	if (ret) goto out;

	/* write eye pattern */
	ret = regmap_write(ahbif, USB_AHBIF_CTRL3,
	  is_host_mode ? priv->host_eyepattern : priv->eyepattern);
	// ret = regmap_write(ahbif, USB_AHBIF_CTRL3, priv->eyepattern);
	if (ret) goto out;
	dev_info(priv->dev, "usb ahbif eye pattern setup\n");

	/* unreset phy */
	ret = reset_control_deassert(priv->rst_phy);
	if (ret) goto out;

	/* delay 50us */
	udelay(50);

	/* unreset phy clk domain */
	ret = reset_control_deassert(priv->rst_phy_clk);
	if (ret) goto out;

	/* delay 100us */
	udelay(100);

	/* unreset hclk domain */
	ret = reset_control_deassert(priv->rst_phy_hclk);
	if (ret) goto out;

	/* enable vbusvalidext & vbusvldextsel */
	val = BIT_AHBIF_CTRL2_VBUSVALIDEXT | BIT_AHBIF_CTRL2_VBUSVLDEXTSEL;
	mask = val;
	ret = regmap_update_bits(ahbif, USB_AHBIF_CTRL2, mask, val);
	if (ret) goto out;
	
	msleep(1);

	dev_info(priv->dev, "phy power on\n");

	mutex_lock(&priv->lock);
	priv->powered = true;
	mutex_unlock(&priv->lock);
	return 0;
out:
	dev_err(priv->dev, "failed to setup phy ret: %d\n", ret);
	return ret;
}

	
static int hi6250_phy_power_off(struct hi6250_priv *priv)
{
	int ret;

	/* waits for a running BC1.2 detection; it always leaves bc_mode = 0 */
	mutex_lock(&priv->lock);
	priv->powered = false;
	mutex_unlock(&priv->lock);

	/* reset controller */
	ret = reset_control_assert(priv->rst_phy_hclk);
	if (ret) goto out;
	udelay(1);

	/* reset phy */
	ret = reset_control_assert(priv->rst_phy_clk);
	if (ret) goto out;
	ret = reset_control_assert(priv->rst_phy);
	if (ret) goto out;

	/* reset usb ahbif */
	ret = reset_control_assert(priv->rst_ahbif);
	if (ret) goto out;
	ret = reset_control_deassert(priv->rst_hclk);
	if (ret) goto out;
	
	msleep(1);

	dev_info(priv->dev, "phy power off\n");

	return 0;
out:
	dev_err(priv->dev, "failed to setup phy ret: %d\n", ret);
	return ret;
}

static int hi6250_phy_start(struct phy *phy)
{
	struct hi6250_priv *priv = phy_get_drvdata(phy);
	return hi6250_phy_power_on(priv);
}

static int hi6250_phy_exit(struct phy *phy)
{
	struct hi6250_priv *priv = phy_get_drvdata(phy);
	return hi6250_phy_power_off(priv);
}

static int hi6250_phy_set_mode(struct phy *phy, enum phy_mode mode, int submode)
{
	struct hi6250_priv *priv = phy_get_drvdata(phy);
	priv->mode = mode;
	return 0;
}

/*
 * BC1.2 detection, step for step the stock detect_charger_type(): DCD (data contact: D+ low for
 * 10 consecutive 1 ms samples, 900 ms timeout -> "unknown", as stock), primary detection (VDP_SRC
 * on D+, D- sensed: no charger port -> SDP), secondary detection (VDM_SRC on D-, D+ sensed:
 * CDP or DCP). Called with priv->lock held and the PHY powered. Unlike stock, VDP_SRC is not kept
 * on after a DCP: bc_mode is always released, which hands D+ back to the controller.
 */
static enum power_supply_usb_type hi6250_bc12_detect(struct hi6250_priv *priv, unsigned int *sts)
{
	struct regmap *a = priv->ahbif;
	enum power_supply_usb_type type;
	unsigned int c4 = 0, v = 0;
	unsigned long expire;
	int low = 0;

	priv->bc_dcd_timeout = false;
	regmap_read(a, USB_AHBIF_BC_CTRL4, &c4);
	regmap_write(a, USB_AHBIF_BC_CTRL3, BC_CTRL3_BC_MODE);
	/* PHY suspend, D- pull-down (IDM_SINK for DCD) */
	regmap_update_bits(a, USB_AHBIF_BC_CTRL4, BC_CTRL4_SUSPENDM | BC_CTRL4_DMPULLDOWN,
			   BC_CTRL4_DMPULLDOWN);
	regmap_update_bits(a, USB_AHBIF_BC_CTRL5, BC_CTRL5_DCD_EN, BC_CTRL5_DCD_EN);
	expire = jiffies + msecs_to_jiffies(900);
	msleep(50);
	while (low < 10) {
		regmap_read(a, USB_AHBIF_BC_STS2, &v);
		low = (v & BC_STS2_FS_VPLUS) ? 0 : low + 1;
		usleep_range(1000, 1200);
		if (time_after(jiffies, expire)) {
			priv->bc_dcd_timeout = true;
			break;
		}
	}
	regmap_update_bits(a, USB_AHBIF_BC_CTRL5, BC_CTRL5_DCD_EN, 0);
	sts[0] = v;
	sts[1] = sts[2] = 0;
	if (priv->bc_dcd_timeout) {
		type = POWER_SUPPLY_USB_TYPE_UNKNOWN;	/* stock: CHARGER_TYPE_UNKNOWN, IIN 1000 mA */
		goto release;
	}

	/* primary detection */
	regmap_update_bits(a, USB_AHBIF_BC_CTRL5, BC_CTRL5_DET,
			   BC_CTRL5_VDAT_SRC_EN | BC_CTRL5_VDAT_DET_EN);
	msleep(40);
	regmap_read(a, USB_AHBIF_BC_STS2, &sts[1]);
	regmap_update_bits(a, USB_AHBIF_BC_CTRL5, BC_CTRL5_DET, 0);
	if (!(sts[1] & BC_STS2_CHG_DET)) {
		type = POWER_SUPPLY_USB_TYPE_SDP;
		goto release;
	}

	/* secondary detection */
	regmap_update_bits(a, USB_AHBIF_BC_CTRL5, BC_CTRL5_DET, BC_CTRL5_DET);
	msleep(40);
	regmap_read(a, USB_AHBIF_BC_STS2, &sts[2]);
	regmap_update_bits(a, USB_AHBIF_BC_CTRL5, BC_CTRL5_DET, 0);
	type = (sts[2] & BC_STS2_CHG_DET) ? POWER_SUPPLY_USB_TYPE_DCP : POWER_SUPPLY_USB_TYPE_CDP;

release:
	regmap_update_bits(a, USB_AHBIF_BC_CTRL4, BC_CTRL4_SUSPENDM | BC_CTRL4_DMPULLDOWN,
			   c4 | BC_CTRL4_SUSPENDM);
	msleep(10);
	regmap_write(a, USB_AHBIF_BC_CTRL3, 0);
	return type;
}

static const char *hi6250_bc12_name(struct hi6250_priv *priv)
{
	switch (priv->bc_type) {
	case POWER_SUPPLY_USB_TYPE_SDP: return "SDP";
	case POWER_SUPPLY_USB_TYPE_CDP: return "CDP";
	case POWER_SUPPLY_USB_TYPE_DCP: return "DCP";
	default: return priv->bc_dcd_timeout ? "UNKNOWN (DCD timeout)" : "UNKNOWN";
	}
}

static void hi6250_bc12_work(struct work_struct *w)
{
	struct hi6250_priv *priv = container_of(to_delayed_work(w), struct hi6250_priv, bc_work);
	unsigned int st, sts[3];
	unsigned long t0;
	bool vbus, changed = false;

	if (regmap_read(priv->pmu, PMIC_STATUS0, &st))
		goto again;
	vbus = st & PMIC_STATUS0_VBUS;

	mutex_lock(&priv->lock);
	if (vbus != priv->vbus) {
		/* edge: forget the old result; the next pass (>= 500 ms later) detects */
		priv->vbus = vbus;
		priv->vbus_seen = false;
		priv->bc_done = false;
		priv->bc_note = false;
		priv->bc_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		changed = true;
		dev_info(priv->dev, "bc12: VBUS %s\n", vbus ? "on" : "off");
	} else if (vbus && !priv->bc_done && !priv->vbus_seen) {
		priv->vbus_seen = true;		/* debounce: one more pass */
	} else if (vbus && !priv->bc_done) {
		/* not detected yet: CURRENT_MAX stays at 500 mA */
		if (!priv->powered || priv->mode == PHY_MODE_USB_HOST) {
			if (!priv->bc_note)
				dev_info(priv->dev, "bc12: %s, detection postponed\n",
					 priv->powered ? "host role" : "PHY off");
			priv->bc_note = true;
		} else {
			t0 = jiffies;
			priv->bc_type = hi6250_bc12_detect(priv, sts);
			priv->bc_done = true;
			changed = true;
			dev_info(priv->dev, "bc12: %s in %u ms (sts2 dcd %04x pri %04x sec %04x)\n",
				 hi6250_bc12_name(priv), jiffies_to_msecs(jiffies - t0),
				 sts[0], sts[1], sts[2]);
		}
	}
	mutex_unlock(&priv->lock);
	if (changed)
		power_supply_changed(priv->psy);
again:
	queue_delayed_work(system_freezable_power_efficient_wq, &priv->bc_work,
			   msecs_to_jiffies(BC12_POLL_MS));
}

static int hi6250_bc12_get_property(struct power_supply *psy, enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct hi6250_priv *priv = power_supply_get_drvdata(psy);

	mutex_lock(&priv->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = priv->vbus;
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = priv->bc_done ? priv->bc_type : POWER_SUPPLY_USB_TYPE_UNKNOWN;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		/* stock charging_core: iin_usb 470 (reg code 500), iin_bc_usb/iin_nonstd 1000, iin_ac 2000 */
		if (!priv->vbus)
			val->intval = 0;
		else if (!priv->bc_done || priv->bc_type == POWER_SUPPLY_USB_TYPE_SDP)
			val->intval = 500000;
		else if (priv->bc_type == POWER_SUPPLY_USB_TYPE_DCP)
			val->intval = 2000000;
		else
			val->intval = 1000000;	/* CDP, unknown (DCD timeout) */
		break;
	default:
		mutex_unlock(&priv->lock);
		return -EINVAL;
	}
	mutex_unlock(&priv->lock);
	return 0;
}

static const enum power_supply_property hi6250_bc12_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc hi6250_bc12_desc = {
	.name		= "hi6250-usb-bc12",
	.type		= POWER_SUPPLY_TYPE_USB,
	.usb_types	= BIT(POWER_SUPPLY_USB_TYPE_SDP) | BIT(POWER_SUPPLY_USB_TYPE_CDP) |
			  BIT(POWER_SUPPLY_USB_TYPE_DCP) | BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties	= hi6250_bc12_props,
	.num_properties	= ARRAY_SIZE(hi6250_bc12_props),
	.get_property	= hi6250_bc12_get_property,
};

static char *hi6250_bc12_supplicants[] = { "charger" };

static void hi6250_bc12_stop(void *data)
{
	cancel_delayed_work_sync(&((struct hi6250_priv *)data)->bc_work);
}

/* Optional: errors leave the PHY working without charger detection. */
static void hi6250_bc12_probe(struct hi6250_priv *priv)
{
	struct power_supply_config cfg = {
		.drv_data = priv,
		.supplied_to = hi6250_bc12_supplicants,
		.num_supplicants = ARRAY_SIZE(hi6250_bc12_supplicants),
	};
	struct device *dev = priv->dev;

	if (!device_property_read_bool(dev, "hisilicon,bc12-charger-detect"))
		return;
	priv->pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "hisilicon,pmic-syscon");
	if (IS_ERR(priv->pmu)) {
		dev_err(dev, "bc12: no hisilicon,pmic-syscon: detection off\n");
		return;
	}
	INIT_DELAYED_WORK(&priv->bc_work, hi6250_bc12_work);
	priv->psy = devm_power_supply_register(dev, &hi6250_bc12_desc, &cfg);
	if (IS_ERR(priv->psy)) {
		dev_err(dev, "bc12: power_supply: %ld: detection off\n", PTR_ERR(priv->psy));
		return;
	}
	if (devm_add_action_or_reset(dev, hi6250_bc12_stop, priv))
		return;
	queue_delayed_work(system_freezable_power_efficient_wq, &priv->bc_work,
			   msecs_to_jiffies(BC12_POLL_MS));
	dev_info(dev, "bc12: charger detection on (VBUS: PMIC 0x06 bit 1, poll %d ms)\n", BC12_POLL_MS);
}

static const struct phy_ops hi6250_phy_ops = {
	.init		= hi6250_phy_start,
	.exit		= hi6250_phy_exit,
	.set_mode = hi6250_phy_set_mode,
	.owner		= THIS_MODULE,
};

static int hi6250_phy_probe(struct platform_device *pdev)
{
	struct phy_provider *phy_provider;
	struct device *dev = &pdev->dev;
	struct phy *phy;
	struct hi6250_priv *priv;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);
	priv->pctrl = syscon_regmap_lookup_by_phandle(dev->of_node,
					"hisilicon,pctrl-syscon");
	if (IS_ERR(priv->pctrl)) {
		dev_err(dev, "no hisilicon,pctrl-syscon\n");
		return PTR_ERR(priv->pctrl);
	}

	priv->ahbif = syscon_regmap_lookup_by_phandle(dev->of_node,
					"hisilicon,ahbif-syscon");
	if (IS_ERR(priv->ahbif)) {
		dev_err(dev, "no hisilicon,ahbif-syscon\n");
		return PTR_ERR(priv->ahbif);
	}
	
	device_property_read_u32(dev, "hisilicon,eye-pattern", &priv->eyepattern);
	device_property_read_u32(dev, "hisilicon,host-eye-pattern", &priv->host_eyepattern);
	
	priv->mode_gpio = devm_gpiod_get_optional(dev, "mode", GPIOD_OUT_LOW);
	if (IS_ERR(priv->mode_gpio))
    return PTR_ERR(priv->mode_gpio);

	priv->rst_ahbif = devm_reset_control_get_exclusive(dev, "ahbif");
	if (IS_ERR(priv->rst_ahbif))
    return dev_err_probe(dev, PTR_ERR(priv->rst_ahbif),
                         "failed to get ahbif reset\n");

	priv->rst_phy =
    devm_reset_control_get_exclusive(dev, "phy");
	if (IS_ERR(priv->rst_phy))
    return dev_err_probe(dev, PTR_ERR(priv->rst_phy),
                         "failed to get phy reset\n");

	priv->rst_phy_clk =
    devm_reset_control_get_exclusive(dev, "phy_clk");
	if (IS_ERR(priv->rst_phy_clk))
    return dev_err_probe(dev, PTR_ERR(priv->rst_phy_clk),
                         "failed to get phy_clk reset\n");

	priv->rst_phy_hclk =
    devm_reset_control_get_exclusive(dev, "phy_hclk");
	if (IS_ERR(priv->rst_phy_hclk))
    return dev_err_probe(dev, PTR_ERR(priv->rst_phy_hclk),
                         "failed to get phy_hclk reset\n");
  
	priv->rst_hclk =
    devm_reset_control_get_exclusive(dev, "hclk");
	if (IS_ERR(priv->rst_hclk))
    return dev_err_probe(dev, PTR_ERR(priv->rst_hclk),
                         "failed to get hclk reset\n");

	hi6250_bc12_probe(priv);

	phy = devm_phy_create(dev, NULL, &hi6250_phy_ops);
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	phy_set_drvdata(phy, priv);
	phy_provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(phy_provider);
}

static const struct of_device_id hi6250_phy_of_match[] = {
	{.compatible = "hisilicon,hi6250-usb-phy",},
	{ },
};
MODULE_DEVICE_TABLE(of, hi6250_phy_of_match);

static struct platform_driver hi6250_phy_driver = {
	.probe	= hi6250_phy_probe,
	.driver = {
		.name	= "hi6250-usb-phy",
		.of_match_table	= hi6250_phy_of_match,
	}
};
module_platform_driver(hi6250_phy_driver);

MODULE_DESCRIPTION("HISILICON Hi6250 USB PHY driver");
MODULE_LICENSE("GPL");
