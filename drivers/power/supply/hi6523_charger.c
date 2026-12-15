// SPDX-License-Identifier: GPL-2.0-only
/*
 * Read-only status driver for the HiSilicon Hi6523 ("SchargerV300") switching charger at I2C
 * 0x6b, as on the Huawei MediaPad M5 lite 10 (bach2).
 *
 * Register map and encodings follow the vendor 4.9 driver
 * (drivers/power/hisi/charger/schargerV300/hisi_scharger_v300.[ch] and
 * drivers/hisi/ap/platform/hi6250/soc_schargerV300_interface.h):
 *
 *   0x04         CHIP_VERSION_4  chip id 0x01, 0x02 or 0x03
 *   0x06         STATUS0         bit 7 buck_ok, bits 5:4 chgstate (3 = done), bit 1 therm, bit 2 dpm
 *   0x07         STATUS1         bit 1 wdt_time_out_n (stayed 1 across an observed expiry, E3)
 *   0x0f         WATCHDOG_IRQ    bit 0: the I2C watchdog expired (latched, write-1-to-clear;
 *                                nothing on mainline clears it). E3: e9 03 -> 00 with 0f = 01
 *   0x60         BUCK_REG0       bits 6:2 input current limit
 *   0x90         CHG_REG0        bit 5 chg_en
 *   0x91         CHG_REG1        bits 4:0 fast charge current
 *   0x92         CHG_REG2        bits 6:3 CV (3800 + 50 mV/step), bits 2:0 termination current
 *   0xa3         SCHG_LOGIC_CTRL bit 0 buck_enb (1 = HiZ)
 *   0xe9         WATCHDOG_CTRL   bits 1:0: 0 off, 1 10 s, 2 20 s, 3 40 s
 *
 * By default the regmap refuses every write: the driver only reports the state the bootloader (or
 * the hardware defaults after a watchdog expiry) left, and warns when that state exceeds the
 * monitored battery's stock limits.
 *
 * With "hisilicon,managed-charging" in DT it manages charging (bring-up docs/mainline-power.md,
 * "P2"), with every value at or below the most conservative stock setting: CV 4100 mV, ICHG 700 mA,
 * termination 300 mA (HW termination on), fast-charge timer 12 h, input limit 1000 mA (code 13 = 1900 mA only
 * via "hisilicon,input-current-limit-microamp"), the chip's I2C watchdog at 40 s, kicked every 10 s.
 * Only those fields are written, each read-modify-write and read back. Any mismatch is re-applied
 * once; an I2C error or a battery voltage above 4150 mV turns charging off. remove/shutdown turn it off.
 * If Linux hangs, the kicks stop and the chip drops chg_en within 40 s.
 *
 * "P4": with "hisilicon,charge-voltage-max-microvolt" (clamped to 4100..4400 mV, the stock vbat_max,
 * 50 mV steps) and a battery temperature (POWER_SUPPLY_PROP_TEMP of "battery"), the CV follows the
 * stock JEITA rows (huawei_charger temp_para): below 0 C and above 50 C no charging, 40..50 C CV 4100,
 * 0..40 C the configured CV. ICHG stays 700 mA (P5 below), at or below every stock row. A stricter row is left
 * only 3 C past its edge (stock hysteresis). Without a temperature the CV is 4100 (P2). The software
 * OVP follows the CV: off above CV + 50 mV (two passes in a row), on again below CV - 100 mV.
 *
 * "P5": with "hisilicon,charge-current-microamp" and IIN 2000 mA, ICHG in the 10..40 C row is that value,
 * clamped to 700..1600 mA (stock ichg_ac 2100 mA less the up to 400 mA the stock bias loop trims off the
 * register when the coulomb counter reads more than the target; this driver has no such loop). Every
 * other state stays at or below the stock row: 5..10 C 1000 mA (stock 2000), 0..5 C 700 mA (stock 700),
 * 40..50 C 700 mA (stock 2100), no temperature 700 mA, battery below 3400 mV 700 mA (stock vbat_para
 * 1950) until 3500 mV, and 700 mA from 38.0 C in the 10..40 C row until below 35.0 C. Without the
 * property ICHG is 700 mA everywhere (P2/P4).
 *
 * "R" (24/7 robustness, docs/mainline-power.md):
 *  - Every pass reads the latched chip events (IRQ0-2 0x0c-0x0e, WATCHDOG_IRQ 0x0f), logs them decoded
 *    (a repeat of the same set at most every 10 min) and clears them (write-1-to-clear, as the vendor
 *    irq_work does), so a second event is visible too. HEALTH reports them for 10 min.
 *  - Every chg_en 1 -> 0 change is logged with its reason: one the driver writes (OVP, temperature,
 *    I2C error, apply failure, restart, stop) or one the chip makes (default mode after a VBUS loss or
 *    an I2C watchdog expiry).
 *  - Stalled charger: chg_en 1 and VBUS, but chgstate 0 (e.g. the 12 h fast-charge safety timer
 *    expired, IRQ1 chg_fast_fault) or chgstate 3 with the battery CV - 150 mV or lower, for two passes.
 *    The loop restarts charging (chg_en 0, 100 ms, 1: the stock "resume charging" sequence) only once
 *    the battery is below CV - 100 mV, at most every 30 min, and never after a pre-/trickle-charge
 *    timer fault. The timer still bounds every continuous charge; a restart needs a real discharge.
 *  - HW termination is enabled only near CV (battery above CV - 100 mV) and outside input-current-limit
 *    and thermal regulation (stock hi6523_set_term_enable()); otherwise a current cut by the input
 *    limit could end the charge early.
 *  - Charge limit: constant_charge_voltage is writable (3900..4400 mV, 50 mV steps). The CV used is
 *    the lower of that and the JEITA row's, so userspace can only lower it (battery longevity).
 *  - After a system resume the loop runs at once (the 40 s chip watchdog may have expired meanwhile).
 *
 * "P6" (stock weak-source step, hi6523_apply_dpm_policy()): the 5 V input DPM threshold is OTG_RESERVE2
 * 0x8e bits 4:1, code 4 = 4675 mV here [V 0x8e = 0x48]. With the DCP input opt-in, charging enabled, the
 * battery below 4000 mV and STATUS0 DPM for 3 passes, it goes to code 3 = 4460 mV with the CV capped at
 * 4150 mV (stock's pair), and back to 4675 mV from 4050 mV, on VBUS loss, at stop and at shutdown.
 */
#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#define HI6523_CHIP_VERSION_4	0x04
#define HI6523_STATUS0		0x06
#define HI6523_STATUS1		0x07
#define HI6523_IRQ0		0x0c
#define HI6523_IRQ1		0x0d
#define HI6523_IRQ2		0x0e
#define HI6523_WDT_IRQ		0x0f
#define HI6523_BUCK_REG0	0x60
#define HI6523_CHG_REG0		0x90
#define HI6523_CHG_REG1		0x91
#define HI6523_CHG_REG2		0x92
#define HI6523_CHG_REG3		0x93
#define HI6523_CHG_REG4		0x94
#define HI6523_OTG_RES2		0x8e	/* OTG_RESERVE2: bits 4:1 = 5 V input DPM (VINDPM) code */
#define OTG_RES2_5V_DPM		GENMASK(4, 1)
#define HI6523_LOGIC_CTRL	0xa3
#define HI6523_WDT_RST		0xe8
#define HI6523_WDT_CTRL		0xe9
#define HI6523_MAX_REG		0xea

#define STATUS0_BUCK_OK		BIT(7)
#define STATUS0_CHGSTATE	GENMASK(5, 4)
#define STATUS0_CHGSTATE_DONE	3
#define STATUS0_ACL		BIT(3)	/* input current limit regulation */
#define STATUS0_DPM		BIT(2)	/* input voltage regulation */
#define STATUS0_THERM		BIT(1)	/* die thermal regulation */
#define CHG_REG0_CHG_EN		BIT(5)
#define CHG_REG4_TERM_EN	BIT(2)
#define LOGIC_CTRL_HIZ		BIT(0)
/* Latched events (vendor soc_schargerV300_interface.h IRQ0/IRQ1/IRQ2, write 1 to clear) */
#define IRQ0_OTMP_140		BIT(0)
#define IRQ0_OCP_SCP		(BIT(3) | BIT(4) | BIT(6) | BIT(7))	/* otg ocp/scp, buck ocp/scp */
#define IRQ1_REGN_OCP		BIT(0)
#define IRQ1_VBAT_OVP		BIT(1)
#define IRQ1_VBUS_UVP		BIT(2)
#define IRQ1_VBUS_OVP		BIT(3)
#define IRQ1_SYS_OCP		BIT(4)
#define IRQ1_FAST_FAULT		BIT(5)	/* fast-charge safety timer [I] */
#define IRQ1_PRE_FAULT		BIT(6)
#define IRQ1_TRI_FAULT		BIT(7)
#define WDT_IRQ_EXPIRED		BIT(0)

struct hi6523 {
	struct device *dev;
	struct regmap *map;
	struct power_supply *psy;
	bool managed;		/* P2 active */
	bool dt_managed;	/* "hisilicon,managed-charging" */
	bool ovp;		/* software OVP tripped: chg_en held 0 until below the release level */
	bool temp_hold;		/* P4: battery too cold or too hot: chg_en held 0 */
	int band;		/* P4: JEITA row (enum hi6523_jeita) */
	int temp_dc;		/* P4: last battery temperature, 0.1 C (INT_MIN: none) */
	int cv_max_mv;		/* P4: CV inside 0..40 C */
	int cv_mv;		/* CV now */
	int ichg_max_ma;	/* P5: ICHG inside 10..38 C */
	int ichg_ma;		/* ICHG now */
	bool warm;		/* P5: 38 C or warmer (until below 35 C): ICHG 700 mA */
	bool vbat_low;		/* P5: battery below 3400 mV (until 3500 mV): ICHG 700 mA */
	unsigned int iin_code;
	unsigned int start_tries;
	unsigned int fails;	/* consecutive failed loop passes (I2C error or readback mismatch) */
	bool no_vbus;		/* VBUS absent on the last pass: re-apply once it returns */
	bool vdpm_low;		/* P6: VINDPM 4460 mV (stock weak-source step), CV capped at 4150 */
	unsigned int dpm_passes;	/* P6: consecutive passes with STATUS0 DPM set */
	bool typec_seen;	/* C3: the FUSB302 TCPM psy was found (and logged) once */
	int typec_last[3];	/* C3: last logged TCPM psy online, usb_type, current_max (mA) */
	/* R: robustness */
	bool chg_en;		/* chg_en as last read or written */
	bool ovp_fault;		/* the software OVP tripped while charging (not a start-up "full" hold) */
	bool cv_lowered;	/* userspace lowered the CV: an OVP trip is the expected hold, not a fault */
	unsigned int ovp_hits;	/* consecutive passes above CV + 50 mV */
	int cv_user_mv;		/* charge limit from constant_charge_voltage, 0 = none */
	bool cv_dirty;		/* cv_user_mv changed: re-apply */
	unsigned int stall;	/* consecutive stalled passes (chg_en 1, VBUS, not charging) */
	bool stall_told;
	u8 irq1_seen;		/* IRQ1 bits since charging last ran */
	unsigned int restarts;
	unsigned long last_restart;
	unsigned int ev_bits;	/* last logged event set (IRQ0 | IRQ1 << 8 | IRQ2 << 16 | WDT << 24) */
	unsigned int ev_repeats;
	unsigned long ev_logged;
	int ev_health;		/* POWER_SUPPLY_HEALTH_* of the last fault event, held P2_EVENT_HOLD */
	unsigned long ev_time;
	struct delayed_work work;
	struct delayed_work start;
};

/* P2 fields: register, mask, value. Order matters: chg_en off first, on last. */
struct hi6523_field { u8 reg, mask, val; const char *name; };
#define P2_IIN_1000 4		/* BUCK_REG0[6:2] code: 1000 mA */
/*
 * DT input-current-limit 2000000 opt-in for a known DCP (MF-08). Code 13 is 1900 mA by the vendor table
 * (stock iin_ac 2000 would be code 14); kept at 13, verified on 2026-11-29 (+680 mA), on the safe side.
 */
#define P2_IIN_1900 13
static struct hi6523_field p2_fields[] = {
	{ 0x90, BIT(5),        0,             "chg_en off" },
	{ 0x92, GENMASK(6, 0), (6 << 3) | 4,  "CV, iterm 300 mA" },	/* CV set by P4 */
	{ 0x91, GENMASK(4, 0), 6,             "ICHG" },		/* code set by P5, 6 = 700 mA */
	{ 0x93, GENMASK(3, 2), 2 << 2,        "fast timer 12 h" },
	{ 0x94, BIT(2),        BIT(2),        "HW termination on" },
	{ 0x60, GENMASK(6, 2), P2_IIN_1000 << 2, "IIN" },
	{ 0xe9, GENMASK(1, 0), 3,             "I2C watchdog 40 s" },
	{ 0x90, BIT(5),        BIT(5),        "chg_en on" },
};
#define P2_CV_MV	4100
#define P2_OVP_MARGIN_MV 50	/* off above CV + 50 mV (4150 at CV 4100) */
#define P2_OVP_RELEASE_MV 100	/* on again below CV - 100 mV (4000 at CV 4100) */
#define P2_VMIN_MV	3300
#define P2_PERIOD	(10 * HZ)
#define VBUS_POLL	(2 * HZ)
#define P2_OVP_PASSES	2	/* software OVP: consecutive passes above CV + 50 mV */
#define P2_RECHG_MV	100	/* restart a stalled charger only below CV - 100 mV */
#define P2_DONE_RECHG_MV 150	/* "done" with the battery this far below CV: HW recharge missed */
#define P2_STALL_PASSES	2
#define P2_RESTART_GAP	(30 * 60 * HZ)
#define P2_EVENT_HOLD	(10 * 60 * HZ)	/* HEALTH shows a latched fault this long; same-set log repeat */
#define P2_CV_USER_MIN_MV 3900
/* P6: stock hi6523_apply_dpm_policy() vterm_vdpm {4150 mV, 4460 mV, 3}, {4400, 4675, 4} */
#define P6_VDPM_HI	(4 << 1)	/* 4675 mV, the chip default here [V 0x8e = 0x48] */
#define P6_VDPM_LO	(3 << 1)	/* 4460 mV */
#define P6_LO_CV_MV	4150
#define P6_DPM_PASSES	3
#define P6_LO_BELOW_MV	4000
#define P6_HI_FROM_MV	4050
#define P2_ICHG_MA	700	/* stock 0..5 C row, the lowest non-zero stock ICHG */
#define P5_ICHG_MAX_MA	1600	/* stock ichg_ac 2100 - 400 mA bias margin */
#define P5_ICHG_COOL_MA	1000	/* 5..10 C (stock 2000) */
#define P5_WARM_DC	380
#define P5_WARM_RELEASE_DC 350
#define P5_VBAT_LOW_MV	3400	/* stock vbat_para: 1950 mA below 3400 mV */
#define P5_VBAT_LOW_RELEASE_MV 3500

/* P4: stock JEITA rows (temp_para), edges in 0.1 C; row i+1 starts at edge[i]. */
enum hi6523_jeita { J_COLD, J_0_5, J_5_10, J_NORMAL, J_40_50, J_HOT, J_UNKNOWN };
static const int jeita_edge_dc[] = { 0, 50, 100, 400, 500 };
static const char * const jeita_name[] = {
	[J_COLD] = "below 0 C: no charging", [J_0_5] = "0..5 C", [J_5_10] = "5..10 C",
	[J_NORMAL] = "10..40 C", [J_40_50] = "40..50 C", [J_HOT] = "above 50 C: no charging",
	[J_UNKNOWN] = "no temperature",
};
#define P4_HYST_DC	30
#define P4_CV_MAX_MV	4400	/* stock vbat_max */

/* Readable windows; FCP (0x20-0x56), ADC (0xb0-0xb5) and eFuse (0xc0-0xd2) are left alone. */
static bool hi6523_readable(struct device *dev, unsigned int reg)
{
	return reg <= 0x13 || (reg >= 0x60 && reg <= 0x70) || (reg >= 0x80 && reg <= 0x81) || reg == HI6523_OTG_RES2 ||
	       (reg >= 0x90 && reg <= 0x9b) || (reg >= 0xa0 && reg <= 0xa5) ||
	       (reg >= 0xe8 && reg <= 0xe9);
}

static bool hi6523_never(struct device *dev, unsigned int reg)
{
	return false;
}

/*
 * Managed mode: only the P2 registers, the watchdog kick and (R) the write-1-to-clear event latches
 * 0x0c-0x0f are writable. The event IRQ line (ao gpio22 line 4) is not used by Linux.
 */
static bool hi6523_p2_writeable(struct device *dev, unsigned int reg)
{
	return reg == 0x60 || reg == HI6523_OTG_RES2 || (reg >= 0x90 && reg <= 0x94) || reg == HI6523_WDT_RST || reg == HI6523_WDT_CTRL ||
	       (reg >= HI6523_IRQ0 && reg <= HI6523_WDT_IRQ);
}

static const struct regmap_config hi6523_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = HI6523_MAX_REG,
	.readable_reg = hi6523_readable,
	.writeable_reg = hi6523_never,
	.volatile_reg = hi6523_readable,
	.precious_reg = hi6523_never,
	.cache_type = REGCACHE_NONE,
};

static const struct regmap_config hi6523_regmap_p2 = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = HI6523_MAX_REG,
	.readable_reg = hi6523_readable,
	.writeable_reg = hi6523_p2_writeable,
	.volatile_reg = hi6523_readable,
	.precious_reg = hi6523_never,
	.cache_type = REGCACHE_NONE,
};

/* Vendor hi6523_set_charge_current(), inverted. */
static int hi6523_ichg_ma(unsigned int code)
{
	if (code <= 9)
		return 100 + 100 * code;
	if (code <= 14)
		return 1000 + 200 * (code - 9);
	if (code <= 24)
		return 2000 + 100 * (code - 14);
	if (code <= 30)
		return 3000 + 200 * (code - 24);
	return 4500;
}

/* Vendor BUCK_REG0[6:2] table (hisi_scharger_v300.c hi6523_get_input_current(); 27..31 read as 3200) */
static int hi6523_iin_ma(unsigned int code)
{
	static const u16 t[] = { 100, 130, 470, 900, 1000, 1080, 1200, 1300, 1400, 1500, 1600, 1700, 1800, 1900,
				 2000, 2100, 2200, 2280, 2400, 2480, 2600, 2680, 2800, 2880, 3000, 3080, 3200 };

	return t[min_t(unsigned int, code, ARRAY_SIZE(t) - 1)];
}

static int hi6523_cv_mv(unsigned int code)
{
	return code >= 14 ? 4500 : 3800 + 50 * code;
}

static int hi6523_read(struct hi6523 *c, unsigned int reg, unsigned int *v)
{
	int ret = regmap_read(c->map, reg, v);

	if (ret)
		dev_err_ratelimited(c->dev, "read 0x%02x failed: %d\n", reg, ret);
	return ret;
}

/* R: the most important active condition; a latched chip fault counts for P2_EVENT_HOLD. */
static int hi6523_health(struct hi6523 *c)
{
	int ev = READ_ONCE(c->ev_health);

	if (READ_ONCE(c->temp_hold))
		return READ_ONCE(c->band) == J_COLD ? POWER_SUPPLY_HEALTH_COLD : POWER_SUPPLY_HEALTH_OVERHEAT;
	if (READ_ONCE(c->ovp_fault))
		return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	if (READ_ONCE(c->stall) >= P2_STALL_PASSES &&
	    (READ_ONCE(c->irq1_seen) & (IRQ1_FAST_FAULT | IRQ1_PRE_FAULT | IRQ1_TRI_FAULT)))
		return POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	if (READ_ONCE(c->fails))
		return POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
	if (ev > POWER_SUPPLY_HEALTH_GOOD && time_before(jiffies, READ_ONCE(c->ev_time) + P2_EVENT_HOLD))
		return ev;
	return POWER_SUPPLY_HEALTH_GOOD;
}

static const enum power_supply_property hi6523_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
};

static int hi6523_get_property(struct power_supply *psy, enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct hi6523 *c = power_supply_get_drvdata(psy);
	unsigned int s0, s1, r;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		ret = hi6523_read(c, HI6523_STATUS0, &s0);
		if (!ret)
			val->intval = !!(s0 & STATUS0_BUCK_OK);
		return ret;
	case POWER_SUPPLY_PROP_STATUS:
		ret = hi6523_read(c, HI6523_STATUS0, &s0) ?: hi6523_read(c, HI6523_CHG_REG0, &r);
		if (ret)
			return ret;
		if (!(s0 & STATUS0_BUCK_OK))
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (FIELD_GET(STATUS0_CHGSTATE, s0) == STATUS0_CHGSTATE_DONE)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (READ_ONCE(c->managed) && READ_ONCE(c->ovp) && !READ_ONCE(c->ovp_fault))
			val->intval = POWER_SUPPLY_STATUS_FULL;	/* held: at or above the charge limit */
		else if (!(r & CHG_REG0_CHG_EN) || !FIELD_GET(STATUS0_CHGSTATE, s0))
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_HEALTH:
		if (READ_ONCE(c->managed)) {
			val->intval = hi6523_health(c);
			return 0;
		}
		ret = hi6523_read(c, HI6523_WDT_IRQ, &s1);
		if (!ret)
			val->intval = (s1 & BIT(0)) ? POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE :
				      POWER_SUPPLY_HEALTH_GOOD;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = hi6523_read(c, HI6523_CHG_REG1, &r);
		if (!ret)
			val->intval = hi6523_ichg_ma(r & 0x1f) * 1000;
		return ret;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = hi6523_read(c, HI6523_CHG_REG2, &r);
		if (!ret)
			val->intval = hi6523_cv_mv((r >> 3) & 0xf) * 1000;
		return ret;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = hi6523_read(c, HI6523_BUCK_REG0, &r);
		if (!ret)
			val->intval = hi6523_iin_ma((r >> 2) & 0x1f) * 1000;
		return ret;
	default:
		return -EINVAL;
	}
}

/*
 * R: charge limit. constant_charge_voltage takes 3900000..4400000 uV (rounded down to 50 mV); the
 * loop uses the lower of it and the JEITA row's CV, so a write can only lower the CV.
 */
static int hi6523_set_property(struct power_supply *psy, enum power_supply_property psp,
			       const union power_supply_propval *val)
{
	struct hi6523 *c = power_supply_get_drvdata(psy);
	int mv = val->intval / 1000;

	if (psp != POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE || !c->dt_managed)
		return -EINVAL;
	if (mv < P2_CV_USER_MIN_MV || mv > P4_CV_MAX_MV)
		return -ERANGE;
	mv = mv / 50 * 50;
	dev_info(c->dev, "managed: charge limit %d mV requested (CV = min(limit, JEITA row CV))\n", mv);
	WRITE_ONCE(c->cv_user_mv, mv);
	WRITE_ONCE(c->cv_dirty, true);
	if (READ_ONCE(c->managed))
		mod_delayed_work(system_wq, &c->work, 0);
	return 0;
}

static int hi6523_property_is_writeable(struct power_supply *psy, enum power_supply_property psp)
{
	struct hi6523 *c = power_supply_get_drvdata(psy);

	return psp == POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE && c->dt_managed;
}

static const struct power_supply_desc hi6523_desc = {
	.name		= "charger",
	.type		= POWER_SUPPLY_TYPE_USB,
	.properties	= hi6523_props,
	.num_properties	= ARRAY_SIZE(hi6523_props),
	.get_property	= hi6523_get_property,
	.set_property	= hi6523_set_property,
	.property_is_writeable = hi6523_property_is_writeable,
};

static int hi6523_battery_mv(void)
{
	struct power_supply *bat = power_supply_get_by_name("battery");
	union power_supply_propval v;
	int ret;

	if (!bat)
		return -ENODEV;
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_VOLTAGE_NOW, &v);
	power_supply_put(bat);
	return ret ? ret : v.intval / 1000;
}

/* P4: battery temperature in 0.1 C, INT_MIN if there is none (the battery driver reports -ENODATA). */
static int hi6523_battery_temp_dc(void)
{
	struct power_supply *bat = power_supply_get_by_name("battery");
	union power_supply_propval v;
	int ret;

	if (!bat)
		return INT_MIN;
	ret = power_supply_get_property(bat, POWER_SUPPLY_PROP_TEMP, &v);
	power_supply_put(bat);
	return ret ? INT_MIN : v.intval;
}

static int hi6523_jeita_row(int dc)
{
	unsigned int i;

	if (dc == INT_MIN)
		return J_UNKNOWN;
	for (i = 0; i < ARRAY_SIZE(jeita_edge_dc); i++)
		if (dc < jeita_edge_dc[i])
			return i;
	return J_HOT;
}

/* Stock hysteresis: a stricter row (further from 10..40 C) is left only 3 C past its edge. */
static int hi6523_jeita_next(int cur, int dc)
{
	int n = hi6523_jeita_row(dc);

	if (cur == J_UNKNOWN || n == J_UNKNOWN || n == cur)
		return n;
	if (cur < J_NORMAL && n > cur)
		return max(cur, hi6523_jeita_row(dc - P4_HYST_DC));
	if (cur > J_NORMAL && n < cur)
		return min(cur, hi6523_jeita_row(dc + P4_HYST_DC));
	return n;
}

/* Take a JEITA row: its CV (or a lower userspace limit) goes into the P2 field table, its hold into temp_hold. */
static void hi6523_jeita_set(struct hi6523 *c, int row)
{
	int user = READ_ONCE(c->cv_user_mv);

	c->band = row;
	c->temp_hold = row == J_COLD || row == J_HOT;
	c->cv_mv = (row >= J_0_5 && row <= J_NORMAL) ? c->cv_max_mv : P2_CV_MV;
	if (user && user < c->cv_mv)
		c->cv_mv = user;
	if (c->vdpm_low && c->cv_mv > P6_LO_CV_MV)
		c->cv_mv = P6_LO_CV_MV;	/* P6: stock pairs VINDPM 4460 with CV <= 4150 */
	p2_fields[1].val = (((c->cv_mv - 3800) / 50) << 3) | 4;	/* CV code, iterm 300 mA */
}

/* hi6523_ichg_ma() inverted, rounding down; only used for 100..2000 mA. */
static unsigned int hi6523_ichg_code(int ma)
{
	if (ma <= 1000)
		return (max(ma, 100) - 100) / 100;
	return 9 + (min(ma, 2000) - 1000) / 200;
}

/* P5: ICHG for the current JEITA row, temperature and battery voltage; never above the stock row. */
static int hi6523_ichg_pick(struct hi6523 *c)
{
	if (c->vbat_low)
		return P2_ICHG_MA;
	switch (c->band) {
	case J_NORMAL:
		return c->warm ? P2_ICHG_MA : c->ichg_max_ma;
	case J_5_10:
		return min(c->ichg_max_ma, P5_ICHG_COOL_MA);
	default:	/* 0..5 C (stock 700), 40..50 C, no temperature; below 0 / above 50 C chg_en is held 0 */
		return P2_ICHG_MA;
	}
}

/* P5: update the warm / low-battery flags (with hysteresis) and the ICHG field; true if ICHG changed. */
static bool hi6523_ichg_update(struct hi6523 *c, int mv)
{
	int ma;

	if (c->temp_dc == INT_MIN)
		c->warm = false;		/* J_UNKNOWN: 700 mA anyway */
	else if (c->temp_dc >= P5_WARM_DC)
		c->warm = true;
	else if (c->temp_dc < P5_WARM_RELEASE_DC)
		c->warm = false;
	if (mv > 0 && mv < P5_VBAT_LOW_MV)
		c->vbat_low = true;
	else if (mv >= P5_VBAT_LOW_RELEASE_MV)
		c->vbat_low = false;
	ma = hi6523_ichg_pick(c);
	if (ma == c->ichg_ma)
		return false;
	c->ichg_ma = ma;
	p2_fields[2].val = hi6523_ichg_code(ma);
	return true;
}

/* R: every chg_en 1 -> 0 the driver makes goes through here (or p2_apply), with its reason. */
static int hi6523_chg_off(struct hi6523 *c, const char *why)
{
	int ret = regmap_update_bits(c->map, HI6523_CHG_REG0, CHG_REG0_CHG_EN, 0);

	if (c->chg_en || ret || !c->fails)
		dev_warn(c->dev, "managed: chg_en %d -> 0 (%s)%s vbat=%d mV\n", c->chg_en, why,
			 ret ? ": write failed" : "", hi6523_battery_mv());
	else
		dev_dbg(c->dev, "managed: chg_en 0 -> 0 (%s)\n", why);
	if (!ret)
		c->chg_en = false;
	return ret;
}

/* Apply one field and read it back. */
static int hi6523_p2_field(struct hi6523 *c, const struct hi6523_field *f)
{
	unsigned int v;
	int ret = regmap_update_bits(c->map, f->reg, f->mask, f->val) ?: regmap_read(c->map, f->reg, &v);

	if (ret)
		return ret;
	if ((v & f->mask) != f->val) {
		dev_err_ratelimited(c->dev, "managed: %s: reg 0x%02x = 0x%02x, want 0x%02x under 0x%02x\n",
				    f->name, f->reg, v, f->val, f->mask);
		return -EIO;
	}
	return 0;
}

/* All P2 fields; chg_en ends at @enable. @hold names the reason when that turns charging off. */
static int hi6523_p2_apply(struct hi6523 *c, bool enable, const char *hold)
{
	unsigned int i, n = ARRAY_SIZE(p2_fields) - (enable ? 0 : 1);
	int ret;

	for (i = 0; i < n; i++) {
		ret = hi6523_p2_field(c, &p2_fields[i]);
		if (ret) {
			hi6523_chg_off(c, "apply failed");
			return ret;
		}
	}
	if (!enable && c->chg_en)
		dev_warn(c->dev, "managed: chg_en 1 -> 0 (held: %s) vbat=%d mV\n", hold, hi6523_battery_mv());
	c->chg_en = enable;
	return 0;
}

/* Do the configured P2 fields (all but the chg_en steps) still hold? */
static bool hi6523_p2_holds(struct hi6523 *c)
{
	unsigned int i, v;

	for (i = 1; i < ARRAY_SIZE(p2_fields) - 1; i++)
		if (regmap_read(c->map, p2_fields[i].reg, &v) ||
		    (v & p2_fields[i].mask) != p2_fields[i].val)
			return false;
	return true;
}

static void hi6523_p2_log(struct hi6523 *c, const char *tag)
{
	unsigned int r[9] = {}, regs[9] = { 0x92, 0x91, 0x93, 0x94, 0x60, 0xe9, 0x90, 0x06, HI6523_OTG_RES2 }, i;

	for (i = 0; i < 9; i++)
		regmap_read(c->map, regs[i], &r[i]);
	dev_info(c->dev, "managed (%s): 92=%02x 91=%02x 93=%02x 94=%02x 60=%02x e9=%02x 90=%02x vbat=%d mV temp=%s%d.%d C jeita=%s cv=%d mV 06=%02x 8e=%02x ichg=%d mA%s%s\n",
		 tag, r[0], r[1], r[2], r[3], r[4], r[5], r[6], hi6523_battery_mv(),
		 c->temp_dc < 0 && c->temp_dc != INT_MIN ? "-" : "",
		 c->temp_dc == INT_MIN ? 0 : abs(c->temp_dc) / 10, c->temp_dc == INT_MIN ? 0 : abs(c->temp_dc) % 10,
		 jeita_name[c->band], c->cv_mv, r[7], r[8], c->ichg_ma, c->warm ? " (warm)" : "",
		 c->vbat_low ? " (vbat low)" : "");
}

/*
 * R: HW termination only near CV and outside input-current-limit and thermal regulation (stock
 * hi6523_set_term_enable() CHG_TERM_ABLE_STATE): a current cut by the input limit must not end the
 * charge at a low state of charge. Not DPM: on the 24/7 adapter STATUS0 shows DPM all the time [V,
 * 06=a4 in 36/36 samples 2026-12-11], so it would disable termination and hold the pack at CV.
 */
static bool hi6523_term_want(struct hi6523 *c, unsigned int s0, int mv)
{
	return mv > c->cv_mv - P2_RECHG_MV && !(s0 & (STATUS0_ACL | STATUS0_THERM));
}

static void hi6523_term_update(struct hi6523 *c, unsigned int s0, int mv)
{
	bool want = hi6523_term_want(c, s0, mv);
	unsigned int v;

	p2_fields[4].val = want ? CHG_REG4_TERM_EN : 0;
	if (regmap_read(c->map, HI6523_CHG_REG4, &v) || (v & CHG_REG4_TERM_EN) == p2_fields[4].val)
		return;
	/* only this field: a full re-apply would toggle chg_en */
	if (!hi6523_p2_field(c, &p2_fields[4]))
		dev_dbg(c->dev, "managed: HW termination %s (STATUS0 0x%02x, vbat %d mV)\n",
			want ? "on" : "off", s0, mv);
}

/* Event bits: IRQ0 0..7, IRQ1 8..15, IRQ2 16..23, WATCHDOG_IRQ 24. */
#define EV_IRQ1(b)	((b) << 8)
#define EV_WDT(b)	((b) << 24)
static const char * const hi6523_ev_names[32] = {
	"otmp_140", "otg_ovp", "otg_uvp", "otg_ocp", "otg_scp", "otmp_jreg", "buck_ocp", "buck_scp",
	"regn_ocp", "vbat_ovp", "vbus_uvp", "vbus_ovp", "sys_ocp", "fast_timer", "pre_timer", "tri_timer",
	"bat_ltmp", "bat_htmp", [24] = "i2c_watchdog",
};

/* R: read, decode, log and clear the latched chip events. Returns the set (0: none or a read error). */
static unsigned int hi6523_events(struct hi6523 *c)
{
	unsigned int v[4], i, bits = 0;
	int health = POWER_SUPPLY_HEALTH_GOOD, n = 0;
	char names[192];

	for (i = 0; i < 4; i++) {
		if (regmap_read(c->map, HI6523_IRQ0 + i, &v[i]))
			return 0;
		bits |= (v[i] & 0xff) << (8 * i);
	}
	if (!bits)
		return 0;
	for (i = 0; i < 4; i++)
		if (v[i])
			regmap_write(c->map, HI6523_IRQ0 + i, v[i]);	/* write 1 to clear (vendor irq_work) */
	c->irq1_seen |= v[1];

	if (v[3] & WDT_IRQ_EXPIRED)
		health = POWER_SUPPLY_HEALTH_WATCHDOG_TIMER_EXPIRE;
	if ((v[0] & IRQ0_OCP_SCP) || (v[1] & (IRQ1_REGN_OCP | IRQ1_SYS_OCP)))
		health = POWER_SUPPLY_HEALTH_OVERCURRENT;
	if (v[1] & (IRQ1_FAST_FAULT | IRQ1_PRE_FAULT | IRQ1_TRI_FAULT))
		health = POWER_SUPPLY_HEALTH_SAFETY_TIMER_EXPIRE;
	if (v[0] & IRQ0_OTMP_140)
		health = POWER_SUPPLY_HEALTH_OVERHEAT;
	if (v[1] & (IRQ1_VBAT_OVP | IRQ1_VBUS_OVP))
		health = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	if (health != POWER_SUPPLY_HEALTH_GOOD) {
		WRITE_ONCE(c->ev_health, health);
		WRITE_ONCE(c->ev_time, jiffies);
	}

	/* e.g. otmp_jreg every pass while the die is in thermal regulation: one line per 10 min */
	if (bits == c->ev_bits && time_before(jiffies, c->ev_logged + P2_EVENT_HOLD)) {
		c->ev_repeats++;
		return bits;
	}
	names[0] = 0;
	for (i = 0; i < 32; i++)
		if (bits & BIT(i))
			n += scnprintf(names + n, sizeof(names) - n, " %s",
				       hi6523_ev_names[i] ? hi6523_ev_names[i] : "?");
	dev_warn(c->dev, "managed: chip events IRQ0=%02x IRQ1=%02x IRQ2=%02x WDT=%02x:%s (cleared; previous set repeated %u time(s))\n",
		 v[0], v[1], v[2], v[3], names, c->ev_repeats);
	c->ev_bits = bits;
	c->ev_repeats = 0;
	c->ev_logged = jiffies;
	return bits;
}

/* R: log a chg_en 1 -> 0 change the chip made by itself (default mode), with the likely cause. */
static void hi6523_track_chg_en(struct hi6523 *c, unsigned int s0, unsigned int r0, unsigned int ev)
{
	bool now = r0 & CHG_REG0_CHG_EN;

	if (c->chg_en && !now)
		dev_warn(c->dev, "managed: chg_en 1 -> 0 by the chip (%s; STATUS0 0x%02x events 0x%08x) vbat=%d mV\n",
			 (ev & EV_WDT(WDT_IRQ_EXPIRED)) ? "I2C watchdog expired: default mode" :
			 (!(s0 & STATUS0_BUCK_OK) || (ev & EV_IRQ1(IRQ1_VBUS_UVP))) ? "VBUS lost: default mode" :
			 "cause unknown", s0, ev, hi6523_battery_mv());
	c->chg_en = now;
}

/* R: chg_en 1 with VBUS, but the chip is not charging (and not because the driver holds it). */
static bool hi6523_stalled_now(struct hi6523 *c, unsigned int s0, unsigned int r0, int mv)
{
	int st = FIELD_GET(STATUS0_CHGSTATE, s0);

	if (!(r0 & CHG_REG0_CHG_EN) || c->ovp || c->temp_hold)
		return false;
	return st == 0 || (st == STATUS0_CHGSTATE_DONE && mv > 0 && mv < c->cv_mv - P2_DONE_RECHG_MV);
}

/*
 * R: restart a stalled charger (chg_en 0, 100 ms, 1: stock's "resume charging"), but only once the
 * battery is below CV - 100 mV, at most every 30 min, and never after a pre-/trickle-charge timer
 * fault (a battery that does not take charge). Whether the toggle re-arms the safety timer is [G]:
 * if it does not, the log shows a restart every 30 min with "chgstate 0" right after it.
 */
static void hi6523_restart(struct hi6523 *c, unsigned int s0, int mv)
{
	u8 f = c->irq1_seen;
	int st = FIELD_GET(STATUS0_CHGSTATE, s0);
	const char *why = (f & IRQ1_FAST_FAULT) ? "fast-charge safety timer expired" :
			  (f & IRQ1_PRE_FAULT) ? "pre-charge timer expired" :
			  (f & IRQ1_TRI_FAULT) ? "trickle-charge timer expired" :
			  st == STATUS0_CHGSTATE_DONE ? "done, but the chip did not recharge" :
			  "chgstate 0, cause unknown";
	bool bad = f & (IRQ1_PRE_FAULT | IRQ1_TRI_FAULT);
	bool low = mv > 0 && mv < c->cv_mv - P2_RECHG_MV;
	bool gap = !c->restarts || time_after(jiffies, c->last_restart + P2_RESTART_GAP);

	if (bad || !low || !gap) {
		if (!c->stall_told)
			dev_warn(c->dev, "managed: charging stopped: %s (STATUS0 0x%02x IRQ1 0x%02x) vbat=%d mV: %s\n",
				 why, s0, f, mv,
				 bad ? "not restarting (pre-/trickle-charge fault: check the battery)" :
				 !low ? "near CV: restart once below CV - 100 mV" : "restart rate limit (30 min)");
		c->stall_told = true;
		return;
	}
	c->restarts++;
	c->last_restart = jiffies;
	dev_warn(c->dev, "managed: charging stopped: %s (STATUS0 0x%02x IRQ1 0x%02x) vbat=%d mV < %d mV: restart #%u\n",
		 why, s0, f, mv, c->cv_mv - P2_RECHG_MV, c->restarts);
	if (hi6523_chg_off(c, "restart: toggling chg_en"))
		return;
	msleep(100);
	if (hi6523_p2_field(c, &p2_fields[ARRAY_SIZE(p2_fields) - 1]))
		return;		/* chg_en stays 0: the next pass sees it and re-applies */
	c->chg_en = true;
	c->irq1_seen = 0;
	c->stall = 0;
	c->stall_told = false;
}

/* P6: write the 5 V VINDPM code (bits 4:1 of 0x8e only) and read it back. */
static int hi6523_vdpm_write(struct hi6523 *c, bool low, const char *why)
{
	unsigned int want = low ? P6_VDPM_LO : P6_VDPM_HI, v = 0;
	int ret = regmap_update_bits(c->map, HI6523_OTG_RES2, OTG_RES2_5V_DPM, want) ?:
		  regmap_read(c->map, HI6523_OTG_RES2, &v);

	if (!ret && (v & OTG_RES2_5V_DPM) != want)
		ret = -EIO;
	dev_info(c->dev, "managed: VDPM %d mV (%s)%s 8e=%02x vbat=%d mV\n", low ? 4460 : 4675, why,
		 ret ? ": write failed" : "", v, hi6523_battery_mv());
	return ret;
}

/*
 * P6: the stock "weak source" step (hi6523_apply_dpm_policy()). On the 5 V DCP input the chip holds
 * VBUS at 4675 mV by cutting the charge current (STATUS0 DPM) when adapter, cable and connector sag.
 * With the DCP input opt-in, charging enabled, the battery below 4000 mV and DPM for 3 passes, lower
 * VINDPM to 4460 mV with the CV capped at 4150 mV (stock's pair; CV first, then VINDPM); back to
 * 4675 mV (VINDPM first, then the CV) from 4050 mV, when not allowed, on VBUS loss and at stop.
 * Returns -EIO on a failed write (the caller counts it as a failed pass).
 */
static int hi6523_vdpm_update(struct hi6523 *c, unsigned int s0, int mv, bool en)
{
	bool allowed = p2_fields[5].val == P2_IIN_1900 << 2 && en;
	unsigned int v;

	c->dpm_passes = (s0 & STATUS0_DPM) ? c->dpm_passes + 1 : 0;
	if (!c->vdpm_low && allowed && mv > 0 && mv < P6_LO_BELOW_MV && c->dpm_passes >= P6_DPM_PASSES) {
		c->vdpm_low = true;
		hi6523_jeita_set(c, c->band);
		if (hi6523_p2_field(c, &p2_fields[1]) || hi6523_vdpm_write(c, true, "input DPM for 3 passes, CV capped 4150 mV")) {
			c->vdpm_low = false;
			hi6523_vdpm_write(c, false, "lowering failed");
			hi6523_jeita_set(c, c->band);
			return -EIO;
		}
		return 0;
	}
	if (c->vdpm_low && (!allowed || mv >= P6_HI_FROM_MV)) {
		if (hi6523_vdpm_write(c, false, !allowed ? "not allowed now" : "battery at 4050 mV or above"))
			return -EIO;
		c->vdpm_low = false;
		hi6523_jeita_set(c, c->band);
		return hi6523_p2_field(c, &p2_fields[1]) ? -EIO : 0;
	}
	/* drift (e.g. a default-mode reset): rewrite the wanted code */
	if (!regmap_read(c->map, HI6523_OTG_RES2, &v) &&
	    (v & OTG_RES2_5V_DPM) != (c->vdpm_low ? P6_VDPM_LO : P6_VDPM_HI))
		return hi6523_vdpm_write(c, c->vdpm_low, "drift, re-applying") ? -EIO : 0;
	return 0;
}

/*
 * C3 (Type-C T1, read only): the FUSB302 (i2c 1-0022) registers its TCPM sink state as the power supply
 * "tcpm-source-psy-1-0022". Look it up by name every pass (optional: no probe dependency, so a FUSB302
 * failure never blocks managed charging) and log online/usb_type/current_max when they change. Nothing
 * here changes the input current limit; that is T1.5.
 */
#define HI6523_TCPM_PSY	"tcpm-source-psy-1-0022"
static void hi6523_typec_poll(struct hi6523 *c)
{
	static const char * const ut[] = {
		[POWER_SUPPLY_USB_TYPE_C] = "C", [POWER_SUPPLY_USB_TYPE_PD] = "PD",
		[POWER_SUPPLY_USB_TYPE_PD_DRP] = "PD_DRP", [POWER_SUPPLY_USB_TYPE_PD_PPS] = "PD_PPS",
	};
	union power_supply_propval v[3] = {};
	enum power_supply_property p[3] = {
		POWER_SUPPLY_PROP_ONLINE, POWER_SUPPLY_PROP_USB_TYPE, POWER_SUPPLY_PROP_CURRENT_MAX,
	};
	struct power_supply *psy = power_supply_get_by_name(HI6523_TCPM_PSY);
	int i, now[3];

	if (!psy)
		return;
	for (i = 0; i < 3; i++)
		if (power_supply_get_property(psy, p[i], &v[i]))
			v[i].intval = -1;
	power_supply_put(psy);
	now[0] = v[0].intval;
	now[1] = v[1].intval;
	now[2] = v[2].intval < 0 ? -1 : v[2].intval / 1000;
	if (c->typec_seen && !memcmp(now, c->typec_last, sizeof(now)))
		return;
	c->typec_seen = true;
	memcpy(c->typec_last, now, sizeof(now));
	dev_info(c->dev, "managed: typec: online=%d usb_type=%s current_max=%d mA (read only, IIN unchanged)\n",
		 now[0], now[1] >= 0 && now[1] < ARRAY_SIZE(ut) && ut[now[1]] ? ut[now[1]] : "unknown", now[2]);
}

static void hi6523_p2_work(struct work_struct *w)
{
	struct hi6523 *c = container_of(to_delayed_work(w), struct hi6523, work);
	unsigned int s0, r0, ev;
	bool row_changed = false, ichg_changed, en;
	int mv, row, st, old_cv;

	if (!c->managed)
		return;
	/* In default mode after unplug the watchdog is off. Only poll
	 * BUCK_OK until the adapter returns, then run the normal checks.
	 */
	if (c->no_vbus && !regmap_read(c->map, HI6523_STATUS0, &s0) &&
	    !(s0 & STATUS0_BUCK_OK)) {
		schedule_delayed_work(&c->work, VBUS_POLL);
		return;
	}
	if (regmap_write(c->map, HI6523_WDT_RST, 1) || regmap_read(c->map, HI6523_STATUS0, &s0) ||
	    regmap_read(c->map, HI6523_CHG_REG0, &r0)) {
		/* Never give up for good: charging goes off (or the chip watchdog drops it); retry next pass. */
		if (!c->fails++)
			hi6523_chg_off(c, "I2C error, retrying every 10 s");
		goto again;
	}
	ev = hi6523_events(c);
	hi6523_track_chg_en(c, s0, r0, ev);
	hi6523_typec_poll(c);
	/*
	 * No VBUS (unplug, adapter or cable dropout): the chip falls back to its default mode (watchdog off,
	 * chg_en 0) and does not keep a 0xe9 write in that state, so a re-apply now only fails readback
	 * (seen 2026-12-11: that used to end managed charging until reboot). Write nothing; re-apply on the
	 * first pass with VBUS back.
	 */
	if (!(s0 & STATUS0_BUCK_OK)) {
		if (!c->no_vbus && c->psy)
			power_supply_changed(c->psy);
		if (!c->no_vbus)
			dev_info(c->dev, "managed: no VBUS (STATUS0 0x%02x): waiting for it\n", s0);
		c->no_vbus = true;
		c->dpm_passes = 0;
		if (c->vdpm_low) {
			/* default mode may reset it anyway; the drift check rewrites it once VBUS is back */
			c->vdpm_low = false;
			hi6523_jeita_set(c, c->band);
			hi6523_vdpm_write(c, false, "VBUS lost");
		}
		c->stall = 0;
		schedule_delayed_work(&c->work, VBUS_POLL);
		return;
	}
	if (c->no_vbus) {
		c->no_vbus = false;
		dev_info(c->dev, "managed: VBUS back (STATUS0 0x%02x)\n", s0);
		if (c->psy)
			power_supply_changed(c->psy);
	}
	c->temp_dc = hi6523_battery_temp_dc();
	row = hi6523_jeita_next(c->band, c->temp_dc);
	if (row != c->band || READ_ONCE(c->cv_dirty)) {
		WRITE_ONCE(c->cv_dirty, false);
		old_cv = c->cv_mv;
		hi6523_jeita_set(c, row);
		if (c->cv_mv < old_cv && READ_ONCE(c->cv_user_mv) == c->cv_mv)
			c->cv_lowered = true;
		row_changed = true;
	}
	mv = hi6523_battery_mv();
	/* software OVP: two passes in a row (stock debounces its VBAT OVP too) */
	if (mv > c->cv_mv + P2_OVP_MARGIN_MV && (r0 & CHG_REG0_CHG_EN)) {
		if (++c->ovp_hits >= P2_OVP_PASSES) {
			c->ovp = true;
			c->ovp_fault = !c->cv_lowered;
			c->ovp_hits = 0;
			hi6523_chg_off(c, c->cv_lowered ? "battery above the lowered charge limit + 50 mV" :
				       "battery above CV + 50 mV (software OVP)");
			r0 &= ~CHG_REG0_CHG_EN;
		}
	} else {
		c->ovp_hits = 0;
		if (c->ovp && mv > 0 && mv < c->cv_mv - P2_OVP_RELEASE_MV) {
			c->ovp = false;
			c->ovp_fault = false;
			c->cv_lowered = false;
			dev_info(c->dev, "managed: battery %d mV < %d mV, charging again\n", mv,
				 c->cv_mv - P2_OVP_RELEASE_MV);
		}
	}
	ichg_changed = hi6523_ichg_update(c, mv);
	en = !c->ovp && !c->temp_hold;
	hi6523_term_update(c, s0, mv);
	if (hi6523_vdpm_update(c, s0, mv, en)) {
		c->fails++;
		goto again;
	}
	if (row_changed || ichg_changed || c->fails || !hi6523_p2_holds(c) || (en && !(r0 & CHG_REG0_CHG_EN)) ||
	    (c->temp_hold && (r0 & CHG_REG0_CHG_EN))) {
		/*
		 * a JEITA row or ICHG change, a failed pass, or e.g. a default-mode reset (watchdog expiry,
		 * VBUS loss): (re-)apply
		 */
		if (!row_changed && !ichg_changed && c->fails < 2)
			hi6523_p2_log(c, "drift, re-applying");
		if (hi6523_p2_apply(c, en, c->temp_hold ? "battery temperature outside 0..50 C" :
				    "battery at or above the charge limit")) {
			/* p2_apply already set chg_en = 0; keep managing and retry on the next pass */
			c->fails++;
			goto again;
		}
		if (c->fails)
			dev_info(c->dev, "managed: recovered after %u failed pass(es)\n", c->fails);
		c->fails = 0;
		c->stall = 0;
		if (row_changed)
			hi6523_p2_log(c, c->temp_hold ? "JEITA row applied, chg_en held 0" : "JEITA row applied");
		else if (ichg_changed)
			hi6523_p2_log(c, "ICHG applied");
		goto again;
	}
	if (hi6523_stalled_now(c, s0, r0, mv)) {
		if (++c->stall >= P2_STALL_PASSES)
			hi6523_restart(c, s0, mv);
	} else {
		st = FIELD_GET(STATUS0_CHGSTATE, s0);
		if (c->stall >= P2_STALL_PASSES)
			dev_info(c->dev, "managed: charging again (STATUS0 0x%02x)\n", s0);
		c->stall = 0;
		c->stall_told = false;
		/* charging (pre/fast) with no new IRQ1 event this pass: forget old timer causes */
		if ((st == 1 || st == 2) && !(ev & EV_IRQ1(0xff)))
			c->irq1_seen = 0;
	}
again:
	schedule_delayed_work(&c->work, P2_PERIOD);
}

static void hi6523_p2_stop(void *data)
{
	struct hi6523 *c = data;

	c->managed = false;
	cancel_delayed_work_sync(&c->work);
	hi6523_chg_off(c, "driver stop");
	if (c->vdpm_low)
		hi6523_vdpm_write(c, false, "driver stop");
}

static void hi6523_p2_start(struct hi6523 *c, unsigned int s0);
static void hi6523_p2_start_work(struct work_struct *w)
{
	struct hi6523 *c = container_of(to_delayed_work(w), struct hi6523, start);
	unsigned int s0;

	if (regmap_read(c->map, HI6523_STATUS0, &s0)) {
		dev_warn_ratelimited(c->dev, "managed: STATUS0 read failed, retrying\n");
		schedule_delayed_work(&c->start, P2_PERIOD);
		return;
	}
	hi6523_p2_start(c, s0);
}

static void hi6523_p2_start_cancel(void *data)
{
	cancel_delayed_work_sync(&((struct hi6523 *)data)->start);
}

static void hi6523_p2_start(struct hi6523 *c, unsigned int s0)
{
	u32 ua = 0, uv = 0, ichg_ua = 0;
	int mv, ret;

	/* A boot on battery must not leave the first plug waiting a minute.
	 * Defer battery reads and all writes until VBUS is present.
	 */
	if (!(s0 & STATUS0_BUCK_OK)) {
		if (!c->no_vbus)
			dev_info(c->dev, "managed: no VBUS (STATUS0 0x%02x): waiting for it\n", s0);
		c->no_vbus = true;
		schedule_delayed_work(&c->start, VBUS_POLL);
		return;
	}
	c->no_vbus = false;
	mv = hi6523_battery_mv();

	if (mv == -ENODEV && c->start_tries++ < 12) {	/* the battery driver may probe later */
		schedule_delayed_work(&c->start, P2_PERIOD);
		return;
	}

	if (mv < P2_VMIN_MV || mv > 4400) {
		dev_info_ratelimited(c->dev, "managed: battery %d mV outside %d..4400 mV: not yet; rechecking every 60 s\n",
				     mv, P2_VMIN_MV);
		schedule_delayed_work(&c->start, 60 * HZ);
		return;
	}
	/* Full battery (e.g. after a stock boot): configure everything but keep chg_en = 0 (the OVP-held state);
	 * the loop enables charging only once the battery is below CV - 100 mV. */
	of_property_read_u32(c->dev->of_node, "hisilicon,charge-voltage-max-microvolt", &uv);
	c->cv_max_mv = clamp_t(int, uv / 1000, P2_CV_MV, P4_CV_MAX_MV) / 50 * 50;
	c->temp_dc = hi6523_battery_temp_dc();
	hi6523_jeita_set(c, hi6523_jeita_row(c->temp_dc));
	if (mv > c->cv_mv + P2_OVP_MARGIN_MV)
		c->ovp = true;
	of_property_read_u32(c->dev->of_node, "hisilicon,input-current-limit-microamp", &ua);
	p2_fields[5].val = (ua >= 2000000 ? P2_IIN_1900 : P2_IIN_1000) << 2;
	/* P5: a raised ICHG only with the DCP input limit (stock: ichg_ac goes with iin_ac), in chip steps */
	of_property_read_u32(c->dev->of_node, "hisilicon,charge-current-microamp", &ichg_ua);
	c->ichg_max_ma = ua >= 2000000 ? clamp_t(int, ichg_ua / 1000, P2_ICHG_MA, P5_ICHG_MAX_MA) : P2_ICHG_MA;
	c->ichg_max_ma = hi6523_ichg_ma(hi6523_ichg_code(c->ichg_max_ma));
	hi6523_ichg_update(c, mv);
	p2_fields[4].val = hi6523_term_want(c, s0, mv) ? CHG_REG4_TERM_EN : 0;
	INIT_DELAYED_WORK(&c->work, hi6523_p2_work);
	ret = hi6523_p2_apply(c, !c->ovp && !c->temp_hold, "battery full at start");
	if (ret) {
		/* R: e.g. a VBUS glitch during the start; chg_en is 0. Never give up for good. */
		dev_err(c->dev, "managed: apply failed (%d): charging off, retrying in 10 s\n", ret);
		schedule_delayed_work(&c->start, P2_PERIOD);
		return;
	}
	c->managed = true;
	if (devm_add_action_or_reset(c->dev, hi6523_p2_stop, c))
		return;
	hi6523_p2_log(c, c->ovp ? "readback ok, battery full: chg_en held 0" :
			 c->temp_hold ? "readback ok, battery temperature: chg_en held 0" : "readback ok");
	schedule_delayed_work(&c->work, P2_PERIOD);
}

static int hi6523_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config cfg = {};
	struct power_supply_battery_info *bat;
	unsigned int id, s0, s1, iin, r0, r1, r2, r3, r4, hiz, wdt, wirq;
	struct hi6523 *c;
	int cv, ichg, ret;

	c = devm_kzalloc(dev, sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->dev = dev;
	i2c_set_clientdata(client, c);
	c->dt_managed = of_property_read_bool(dev->of_node, "hisilicon,managed-charging");
	c->map = devm_regmap_init_i2c(client, c->dt_managed ? &hi6523_regmap_p2 : &hi6523_regmap);
	if (IS_ERR(c->map))
		return PTR_ERR(c->map);

	ret = hi6523_read(c, HI6523_CHIP_VERSION_4, &id);
	if (ret)
		return ret;
	if (id < 1 || id > 3)
		return dev_err_probe(dev, -ENODEV, "chip id 0x%02x is not a Hi6523\n", id);

	ret = hi6523_read(c, HI6523_STATUS0, &s0) ?: hi6523_read(c, HI6523_STATUS1, &s1) ?:
	      hi6523_read(c, HI6523_BUCK_REG0, &iin) ?: hi6523_read(c, HI6523_CHG_REG0, &r0) ?:
	      hi6523_read(c, HI6523_CHG_REG1, &r1) ?: hi6523_read(c, HI6523_CHG_REG2, &r2) ?:
	      hi6523_read(c, HI6523_CHG_REG3, &r3) ?: hi6523_read(c, HI6523_CHG_REG4, &r4) ?:
	      hi6523_read(c, HI6523_LOGIC_CTRL, &hiz) ?: hi6523_read(c, HI6523_WDT_CTRL, &wdt) ?:
	      hi6523_read(c, HI6523_WDT_IRQ, &wirq);
	if (ret)
		return ret;
	cv = hi6523_cv_mv((r2 >> 3) & 0xf);
	ichg = hi6523_ichg_ma(r1 & 0x1f);
	dev_info(dev, "hi6523: id=%02x st0=%02x st1=%02x buck0=%02x chg0..4=%02x,%02x,%02x,%02x,%02x hiz=%02x wdt=%02x wdt_irq=%02x -> chg_en=%d cv=%d mV ichg=%d mA iin=%d mA (read-only)\n",
		 id, s0, s1, iin, r0, r1, r2, r3, r4, hiz, wdt, wirq, !!(r0 & CHG_REG0_CHG_EN), cv, ichg,
		 hi6523_iin_ma((iin >> 2) & 0x1f));
	/* read-only unless managed */

	if (of_property_read_bool(dev->of_node, "hisilicon,managed-charging")) {
		INIT_DELAYED_WORK(&c->start, hi6523_p2_start_work);
		ret = devm_add_action_or_reset(dev, hi6523_p2_start_cancel, c);
		if (ret)
			return ret;
		hi6523_p2_start(c, s0);
	}

	cfg.drv_data = c;
	cfg.fwnode = dev_fwnode(dev);
	c->psy = devm_power_supply_register(dev, &hi6523_desc, &cfg);
	if (IS_ERR(c->psy))
		return dev_err_probe(dev, PTR_ERR(c->psy), "power_supply register failed\n");

	/* Charger supplies do not get psy->battery_info from the core; look it up here. */
	if (power_supply_get_battery_info(c->psy, &bat)) {
		dev_warn(dev, "no monitored-battery: cannot compare against stock limits\n");
		return 0;
	}
	if (bat->constant_charge_voltage_max_uv > 0 && cv * 1000 > bat->constant_charge_voltage_max_uv)
		dev_warn(dev, "CV %d mV exceeds the battery's %d uV (left by the bootloader)\n",
			 cv, bat->constant_charge_voltage_max_uv);
	if (bat->constant_charge_current_max_ua > 0 &&
	    ichg * 1000 > bat->constant_charge_current_max_ua)
		dev_warn(dev, "ICHG %d mA exceeds the battery's %d uA (left by the bootloader)\n",
			 ichg, bat->constant_charge_current_max_ua);
	power_supply_put_battery_info(c->psy, bat);
	return 0;
}

static const struct of_device_id hi6523_of_match[] = {
	{ .compatible = "hisilicon,hi6523-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi6523_of_match);

static void hi6523_shutdown(struct i2c_client *client)
{
	struct hi6523 *c = i2c_get_clientdata(client);

	if (c && c->managed) {
		c->managed = false;
		cancel_delayed_work_sync(&c->work);
		hi6523_chg_off(c, "shutdown");
		if (c->vdpm_low)
			hi6523_vdpm_write(c, false, "shutdown");
	}
}

/* R: s2idle stops the 10 s kicks; the chip watchdog may have dropped chg_en (40 s). Check at once. */
static int hi6523_resume(struct device *dev)
{
	struct hi6523 *c = dev_get_drvdata(dev);

	if (c && READ_ONCE(c->managed))
		mod_delayed_work(system_wq, &c->work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(hi6523_pm, NULL, hi6523_resume);

static struct i2c_driver hi6523_driver = {
	.probe = hi6523_probe,
	.shutdown = hi6523_shutdown,
	.driver = {
		.name = "hi6523-charger",
		.of_match_table = hi6523_of_match,
		.pm = pm_sleep_ptr(&hi6523_pm),
	},
};
module_i2c_driver(hi6523_driver);

MODULE_DESCRIPTION("HiSilicon Hi6523 charger: status, optional conservative managed charging");
MODULE_LICENSE("GPL");
