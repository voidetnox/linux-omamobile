// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77779 battery charger: status, charge inhibit, charge voltage
 * and USB OTG VBUS.
 *
 * The charger runs under its own (OTP) and the bootloader's settings. This
 * driver reports what it is doing and can stop charging: inhibit-charge puts
 * it in buck-only mode, so the battery is no longer charged and USB powers
 * the system, though with the battery near full the battery still supplies
 * part of the load. The charge thresholds do the same by the battery's
 * capacity. For host mode it supplies VBUS (its chgin-otg regulator).
 *
 * With a monitored-battery that gives constant-charge-voltage-max-microvolt,
 * constant-charge-current-max-microamp and both temperature ranges, it also
 * sets the charge (CV) voltage from the battery's temperature, read from the
 * supply this charger feeds (the fuel gauge): the full voltage inside
 * alert-celsius, a reduced one between alert-celsius and
 * operating-range-celsius, and no charging outside it; and while charging is
 * allowed it keeps the charge current at or below the battery's maximum.
 * Each edge has MAX77779_TEMP_HYST of hysteresis: a range is entered at its
 * edge and left only that far back inside the neighbouring one. Until the
 * first battery temperature the voltage the bootloader set is left alone;
 * once there has been one, a missed reading stops charging, in the voltage
 * range already set, until a reading comes back. The charger's own JEITA
 * protection stays as configured.
 *
 * The input current limit follows the supply this charger is fed by (the
 * USB-C port's TCPM: its current_max, i.e. the PD contract or the Type-C
 * Rp level), up to 3 A, and userspace can set it (0.1-3 A) until the port's
 * supply next changes. When the port reports no current (a detach, or a
 * default-Rp source), the chip's own limit is left. The chip goes back to
 * its 500 mA reset value after an input re-detection, so the poll puts the
 * limit back. The interrupt registers (clear on read) are never read, and
 * the state is polled.
 *
 * Register fields from Google's driver (google-modules/bms at 183509aff980:
 * max77779_charger.c, GPL, and max77779_v20240115_regs.h).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/regulator/driver.h>
#include <linux/workqueue.h>

#define MAX77779_CHG_INT_OK		0xb6
#define  MAX77779_CHGIN_OK		BIT(6)
#define  MAX77779_WCIN_OK		BIT(5)
#define  MAX77779_INPUT_OK		(MAX77779_CHGIN_OK | MAX77779_WCIN_OK)
#define MAX77779_CHG_DETAILS_01		0xb8
#define  MAX77779_CHG_DTLS		GENMASK(3, 0)
#define MAX77779_CHG_CNFG_00		0xbc
#define  MAX77779_MODE			GENMASK(3, 0)
#define  MAX77779_MODE_OFF		0x0
#define  MAX77779_MODE_BUCK		0x4
#define  MAX77779_MODE_CHG_BUCK		0x5
#define MAX77779_CHG_CNFG_02		0xbe
#define  MAX77779_CHGCC			GENMASK(5, 0)
#define MAX77779_CHG_CNFG_04		0xc0
#define  MAX77779_CHG_CV_PRM		GENMASK(5, 0)
#define MAX77779_CHG_CNFG_08		0xc4
#define  MAX77779_THM1_JEITA_EN		BIT(2)
#define MAX77779_CHG_CNFG_09		0xc5
#define  MAX77779_CHGIN_ILIM		GENMASK(6, 0)

#define MAX77779_POLL_MS		10000
/* Resume this far below the end threshold when the start threshold is 0 or not below it */
#define MAX77779_RESUME_GAP		5

static char *battery_psy = "max77779-battery";
module_param(battery_psy, charp, 0444);
MODULE_PARM_DESC(battery_psy, "Battery power supply whose capacity the charge thresholds follow");

/*
 * How long an external OTG boost can go on driving CHGIN after a reset: the
 * Pixel 9a's RT9470 keeps its OTG bit through a warm reset, and its own
 * watchdog ends it after 40 s.
 */
#define MAX77779_OTG_LEFT_MS		45000
#define MAX77779_ILIM_MIN_UA		100000
#define MAX77779_ILIM_MAX_UA		3000000

/*
 * The charge voltage outside alert-celsius, unless the battery gives its
 * own: 4.2 V, the lowest step of the Pixel 9 Pro XL's stock step-charging
 * table (caimito zuma-komodo-battery.dtsi, google,chg-cv-limits 4.2-4.48 V),
 * the only one stock allows at every temperature at which it charges.
 */
#define MAX77779_CV_ALERT_UV		4200000

/* Hysteresis at the temperature edges, in tenths of a degree: 2 C. */
#define MAX77779_TEMP_HYST		20

/* The battery temperature ranges, coldest first. */
enum {
	MAX77779_TEMP_COLD,		/* below operating-range-celsius: no charging */
	MAX77779_TEMP_COOL,		/* below alert-celsius: reduced voltage */
	MAX77779_TEMP_NORMAL,		/* inside alert-celsius: full voltage */
	MAX77779_TEMP_WARM,		/* above alert-celsius: reduced voltage */
	MAX77779_TEMP_HOT,		/* above operating-range-celsius: no charging */
};

/* CHG_DETAILS_01.CHG_DTLS */
enum {
	MAX77779_DTLS_DEAD_BATTERY = 0x0,
	MAX77779_DTLS_FAST_CC = 0x1,
	MAX77779_DTLS_FAST_CV = 0x2,
	MAX77779_DTLS_TOP_OFF = 0x3,
	MAX77779_DTLS_DONE = 0x4,
};

struct max77779_charger {
	struct device *dev;
	struct regmap *map;
	struct power_supply *psy;
	struct delayed_work poll;
	/* serialises the mode changes */
	struct mutex lock;
	unsigned int last;
	int behaviour;
	bool held;
	/* the OTG boost that sources VBUS: optional, external */
	struct regulator *boost;
	bool otg;
	/* found in standby at probe: an OTG session a reset cut short */
	bool otg_left;
	unsigned long otg_left_until;
	/* charge voltage control, only with a monitored battery */
	struct power_supply_battery_info *info;
	int cv_found_uv;
	int cv_uv;
	bool too_hot_or_cold;
	/* Charging stopped at the end threshold; both thresholds in percent */
	bool stopped;
	int end;
	int start;
	/* the battery's temperature range, -1 before the first reading */
	int temp_range;
	/* a reading was missed since the last one that came */
	bool temp_missed;
	/* the input limit asked for, in uA; 0: leave the chip's own */
	int ilim_ua;
};

static bool max77779_charger_readable(struct device *dev, unsigned int reg)
{
	return reg >= MAX77779_CHG_INT_OK && reg <= MAX77779_CHG_CNFG_09;
}

static bool max77779_charger_writeable(struct device *dev, unsigned int reg)
{
	return reg == MAX77779_CHG_CNFG_00 || reg == MAX77779_CHG_CNFG_02 ||
	       reg == MAX77779_CHG_CNFG_04 || reg == MAX77779_CHG_CNFG_09;
}

/* CHGIN_ILIM: 0 off, 1-3 100 mA, then 125 mA in 25 mA steps */
static int max77779_ilim_to_ua(unsigned int v)
{
	return !v ? 0 : v < 4 ? 100000 : 125000 + (v - 4) * 25000;
}

static unsigned int max77779_ua_to_ilim(int ua)
{
	ua = clamp(ua, MAX77779_ILIM_MIN_UA, MAX77779_ILIM_MAX_UA);
	return ua < 125000 ? 1 : 4 + (ua - 125000) / 25000;
}

/* Put the asked-for limit back if the chip has another; under chg->lock. */
static int max77779_charger_apply_ilim(struct max77779_charger *chg)
{
	unsigned int v, want;
	int ret;

	/* While the boost sources VBUS, CHGIN is no input to limit. */
	if (!chg->ilim_ua || chg->otg)
		return 0;
	want = max77779_ua_to_ilim(chg->ilim_ua);
	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_09, &v);
	if (ret)
		return ret;
	if (FIELD_GET(MAX77779_CHGIN_ILIM, v) == want)
		return 0;
	ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_09,
				 MAX77779_CHGIN_ILIM,
				 FIELD_PREP(MAX77779_CHGIN_ILIM, want));
	if (ret)
		return ret;
	dev_dbg(chg->dev, "input limit %d uA\n", max77779_ilim_to_ua(want));
	return 0;
}

static const struct regmap_config max77779_charger_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77779_CHG_CNFG_09,
	.readable_reg = max77779_charger_readable,
	.writeable_reg = max77779_charger_writeable,
	.cache_type = REGCACHE_NONE,
};

/* CHG_CNFG_00 is not behind CHGPROT (unlike CNFG_01, 03, 07-08 and 13 on). */
static int max77779_charger_set_mode(struct max77779_charger *chg,
				     unsigned int mode)
{
	return regmap_update_bits(chg->map, MAX77779_CHG_CNFG_00,
				  MAX77779_MODE, mode);
}

/*
 * The mode to go back to when nothing else holds the charger: buck only
 * while userspace inhibits charging, the battery is too hot or too cold
 * to charge or its capacity is at the end threshold, charging and buck
 * otherwise. Under chg->lock.
 */
static unsigned int max77779_charger_idle_mode(struct max77779_charger *chg)
{
	return chg->held || chg->too_hot_or_cold || chg->stopped ?
	       MAX77779_MODE_BUCK : MAX77779_MODE_CHG_BUCK;
}

/* Charging resumes at the start threshold, or MAX77779_RESUME_GAP below the end */
static int max77779_charger_resume_at(int end, int start)
{
	return start && start < end ? start : max(end - MAX77779_RESUME_GAP, 0);
}

/* CHG_CV_PRM: 4.0 V + 10 mV steps to 0x37 (4.55 V), then 3.8 and 3.9 V */
static int max77779_cv_to_uv(unsigned int v)
{
	if (v < 0x38)
		return 4000000 + v * 10000;
	if (v == 0x38)
		return 3800000;
	if (v == 0x39)
		return 3900000;
	return -EINVAL;
}

static unsigned int max77779_uv_to_cv(int uv)
{
	if (uv >= 4550000)
		return 0x37;
	if (uv < 4000000)
		return uv < 3900000 ? 0x38 : 0x39;
	return (uv - 4000000) / 10000;
}

static int max77779_charger_read_cv(struct max77779_charger *chg, int *uv)
{
	unsigned int v;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_04, &v);
	if (ret)
		return ret;
	ret = max77779_cv_to_uv(FIELD_GET(MAX77779_CHG_CV_PRM, v));
	if (ret < 0)
		return ret;
	*uv = ret;
	return 0;
}

/* CHGCC as Google's driver reads and writes it */
static int max77779_cc_to_ua(unsigned int v)
{
	if (!v)
		return 0;
	if (v < 3)
		return 133000;
	if (v >= 0x3c)
		return 4000000;
	return 133000 + (v - 2) * 66670;
}

static unsigned int max77779_ua_to_cc(int ua)
{
	if (ua <= 200000)
		return 0x03;
	if (ua >= 4000000)
		return 0x3c;
	return 0x3 + (ua - 200000) / 66670;
}

/* Never charge faster than the battery's constant-charge-current-max. */
static int max77779_charger_cap_cc(struct max77779_charger *chg)
{
	int cap = chg->info->constant_charge_current_max_ua;
	unsigned int v, want;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_02, &v);
	if (ret)
		return ret;
	if (max77779_cc_to_ua(FIELD_GET(MAX77779_CHGCC, v)) <= cap)
		return 0;
	want = max77779_ua_to_cc(cap);
	ret = regmap_update_bits(chg->map, MAX77779_CHG_CNFG_02, MAX77779_CHGCC, want);
	if (!ret)
		dev_info(chg->dev, "charge current capped at %d uA\n",
			 max77779_cc_to_ua(want));
	return ret;
}

static int max77779_charger_write_cv(struct max77779_charger *chg, int uv)
{
	return regmap_update_bits(chg->map, MAX77779_CHG_CNFG_04,
				  MAX77779_CHG_CV_PRM, max77779_uv_to_cv(uv));
}

static int max77779_charger_status(struct max77779_charger *chg, int *status)
{
	unsigned int ok, dtls;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	if (!(ok & MAX77779_INPUT_OK))
		*status = POWER_SUPPLY_STATUS_DISCHARGING;
	else if (chg->held || chg->too_hot_or_cold || READ_ONCE(chg->stopped))
		*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
	else
		switch (FIELD_GET(MAX77779_CHG_DTLS, dtls)) {
		case MAX77779_DTLS_DEAD_BATTERY:
		case MAX77779_DTLS_FAST_CC:
		case MAX77779_DTLS_FAST_CV:
		case MAX77779_DTLS_TOP_OFF:
			*status = POWER_SUPPLY_STATUS_CHARGING;
			break;
		case MAX77779_DTLS_DONE:
			*status = POWER_SUPPLY_STATUS_FULL;
			break;
		default:
			*status = POWER_SUPPLY_STATUS_NOT_CHARGING;
		}

	return 0;
}

static int max77779_charger_charge_type(struct max77779_charger *chg, int *type)
{
	unsigned int ok, dtls;
	int ret;

	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok);
	if (ret)
		return ret;
	ret = regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	if (!(ok & MAX77779_INPUT_OK) || chg->held || chg->too_hot_or_cold ||
	    READ_ONCE(chg->stopped)) {
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
		return 0;
	}

	switch (FIELD_GET(MAX77779_CHG_DTLS, dtls)) {
	case MAX77779_DTLS_DEAD_BATTERY:
		*type = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case MAX77779_DTLS_FAST_CC:
		*type = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	case MAX77779_DTLS_FAST_CV:
	case MAX77779_DTLS_TOP_OFF:
		*type = POWER_SUPPLY_CHARGE_TYPE_STANDARD;
		break;
	default:
		*type = POWER_SUPPLY_CHARGE_TYPE_NONE;
	}

	return 0;
}

static int max77779_charger_get_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 union power_supply_propval *val)
{
	struct max77779_charger *chg = power_supply_get_drvdata(psy);
	unsigned int v;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		/* While it sources VBUS, CHGIN carries our own boost: no input. */
		if (READ_ONCE(chg->otg)) {
			val->intval = 0;
			return 0;
		}
		ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &v);
		if (ret)
			return ret;
		val->intval = !!(v & MAX77779_INPUT_OK);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		if (READ_ONCE(chg->otg)) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			return 0;
		}
		return max77779_charger_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return max77779_charger_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		/* CHGIN_ILIM: 0 off, 1-3 100 mA, then 125 mA in 25 mA steps */
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_09, &v);
		if (ret)
			return ret;
		val->intval = max77779_ilim_to_ua(FIELD_GET(MAX77779_CHGIN_ILIM, v));
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		/* CHGCC as Google's driver reads it: 0 off, 1-2 133 mA, 4 A max */
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_02, &v);
		if (ret)
			return ret;
		v = FIELD_GET(MAX77779_CHGCC, v);
		if (!v)
			val->intval = 0;
		else if (v < 3)
			val->intval = 133000;
		else if (v >= 0x3c)
			val->intval = 4000000;
		else
			val->intval = 133000 + (v - 2) * 66670;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		return max77779_charger_read_cv(chg, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		if (!chg->info)
			return -ENODATA;
		val->intval = chg->info->constant_charge_voltage_max_uv;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR:
		val->intval = chg->behaviour;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD:
		/* The level in force: 75 for an end of 80 and a start of 0 */
		scoped_guard(mutex, &chg->lock)
			val->intval = chg->end >= 100 ? chg->start :
				      max77779_charger_resume_at(chg->end, chg->start);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD:
		scoped_guard(mutex, &chg->lock)
			val->intval = chg->end;
		return 0;
	default:
		return -EINVAL;
	}
}

static int max77779_charger_set_property(struct power_supply *psy,
					 enum power_supply_property psp,
					 const union power_supply_propval *val)
{
	struct max77779_charger *chg = power_supply_get_drvdata(psy);
	bool hold;
	int ret;

	if (psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT) {
		if (val->intval < MAX77779_ILIM_MIN_UA ||
		    val->intval > MAX77779_ILIM_MAX_UA)
			return -EINVAL;
		scoped_guard(mutex, &chg->lock) {
			chg->ilim_ua = val->intval;
			ret = max77779_charger_apply_ilim(chg);
		}
		if (ret)
			return ret;
		power_supply_changed(chg->psy);
		return 0;
	}

	if (psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD ||
	    psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD) {
		bool is_end = psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;

		/* Each is checked on its own, so the order of two writes does not matter */
		if (is_end ? val->intval < 1 || val->intval > 100 :
			     val->intval < 0 || val->intval >= 100)
			return -EINVAL;
		scoped_guard(mutex, &chg->lock) {
			if (is_end) {
				chg->end = val->intval;
				if (chg->start >= chg->end)
					chg->start = 0;
			} else {
				chg->start = val->intval;
			}
		}
		/* Apply now, not at the next poll */
		mod_delayed_work(system_freezable_wq, &chg->poll, 0);
		return 0;
	}

	if (psp != POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR)
		return -EINVAL;
	if (val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO &&
	    val->intval != POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE)
		return -EINVAL;

	hold = val->intval == POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;

	scoped_guard(mutex, &chg->lock) {
		if (chg->otg)
			return -EBUSY;
		if (hold != chg->held && !chg->too_hot_or_cold) {
			ret = max77779_charger_set_mode(chg, hold || chg->stopped ?
							MAX77779_MODE_BUCK :
							MAX77779_MODE_CHG_BUCK);
			if (ret)
				return ret;
			chg->otg_left = false;
		}
		chg->held = hold;
		chg->behaviour = val->intval;
	}

	power_supply_changed(chg->psy);
	return 0;
}

static int max77779_charger_property_is_writeable(struct power_supply *psy,
						  enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       psp == POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

/* The USB-C port's supply (TCPM) changed: follow its current_max. */
static void max77779_charger_external_power_changed(struct power_supply *psy)
{
	struct max77779_charger *chg = power_supply_get_drvdata(psy);
	union power_supply_propval val;

	if (power_supply_get_property_from_supplier(psy, POWER_SUPPLY_PROP_CURRENT_MAX,
						    &val))
		val.intval = 0;

	guard(mutex)(&chg->lock);
	/*
	 * TCPM reports 0 on a detach, and with this TCPC also on a default-Rp
	 * attach (it can't tell the Rp level). Forget the limit then, a
	 * userspace one too, and leave the chip's own: a new input's
	 * detection puts it back to 500 mA.
	 */
	if (val.intval <= 0) {
		chg->ilim_ua = 0;
		return;
	}
	chg->ilim_ua = clamp(val.intval, MAX77779_ILIM_MIN_UA,
			     MAX77779_ILIM_MAX_UA);
	if (max77779_charger_apply_ilim(chg))
		dev_warn(chg->dev, "cannot set the input limit\n");
}

static const enum power_supply_property max77779_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD,
	POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD,
};

static const struct power_supply_desc max77779_charger_desc = {
	.name = "max77779-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = max77779_charger_props,
	.num_properties = ARRAY_SIZE(max77779_charger_props),
	.get_property = max77779_charger_get_property,
	.set_property = max77779_charger_set_property,
	.property_is_writeable = max77779_charger_property_is_writeable,
	.external_power_changed = max77779_charger_external_power_changed,
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
};

/*
 * VBUS for a device on the USB-C port, from an external boost (the Pixel 9a's
 * RT9470): the charger is put in standby first and then the boost is enabled,
 * as Google's ext-otg-only use case does. That order is why the boost is
 * enabled from here and is not this regulator's supply: a supply is enabled
 * before the regulator's own enable op runs, which would put the boost on
 * CHGIN with the charger still charging. The charger's own boost mode (0xa)
 * is not used: nothing here has run it.
 */
static int max77779_charger_otg_enable(struct regulator_dev *rdev)
{
	struct max77779_charger *chg = rdev_get_drvdata(rdev);
	unsigned int v;
	int ret;

	if (!chg->boost)
		return -EOPNOTSUPP;

	guard(mutex)(&chg->lock);
	/* An input on CHGIN or on the wireless WCIN: don't boost into it. */
	ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &v);
	if (ret)
		return ret;
	if (v & MAX77779_INPUT_OK)
		return -EBUSY;

	ret = max77779_charger_set_mode(chg, MAX77779_MODE_OFF);
	if (ret)
		return ret;

	ret = regulator_enable(chg->boost);
	if (ret) {
		max77779_charger_set_mode(chg, max77779_charger_idle_mode(chg));
		return ret;
	}
	WRITE_ONCE(chg->otg, true);
	/* A new session: the mode is otg_disable()'s to put back now. */
	chg->otg_left = false;
	/* online and status follow chg->otg */
	power_supply_changed(chg->psy);

	return 0;
}

static int max77779_charger_otg_disable(struct regulator_dev *rdev)
{
	struct max77779_charger *chg = rdev_get_drvdata(rdev);
	int ret;

	guard(mutex)(&chg->lock);
	ret = regulator_disable(chg->boost);
	if (ret)
		return ret;
	ret = max77779_charger_set_mode(chg, max77779_charger_idle_mode(chg));
	if (ret)
		return ret;
	WRITE_ONCE(chg->otg, false);
	power_supply_changed(chg->psy);

	return 0;
}

static int max77779_charger_otg_is_enabled(struct regulator_dev *rdev)
{
	struct max77779_charger *chg = rdev_get_drvdata(rdev);

	guard(mutex)(&chg->lock);
	return chg->otg;
}

static const struct regulator_ops max77779_charger_otg_ops = {
	.enable = max77779_charger_otg_enable,
	.disable = max77779_charger_otg_disable,
	.is_enabled = max77779_charger_otg_is_enabled,
};

static const struct regulator_desc max77779_charger_otg_desc = {
	.name = "chgin-otg",
	.of_match = "chgin-otg-regulator",
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.ops = &max77779_charger_otg_ops,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

/*
 * Standby found at probe is an OTG session that a reset cut short (see
 * probe). Go back to charging and buck, as otg_disable() would have, but only
 * once CHGIN and WCIN show no input: the external boost can outlive the reset
 * and go on driving CHGIN until its own watchdog stops it, and charging is
 * not turned on into the phone's own boost. Once MAX77779_OTG_LEFT_MS have
 * passed the boost is off whatever it was doing, so an input still there is
 * a charger, and charging it is.
 */
static void max77779_charger_end_left_otg(struct max77779_charger *chg,
					  bool input)
{
	guard(mutex)(&chg->lock);
	if (!chg->otg_left)
		return;
	if (input && time_before(jiffies, chg->otg_left_until))
		return;
	/* A failed write is tried again at the next poll. */
	if (max77779_charger_set_mode(chg, max77779_charger_idle_mode(chg)))
		return;
	chg->otg_left = false;
	dev_info(chg->dev,
		 "back to charging and buck after the OTG session a reset cut short: %s\n",
		 input ? "the boost's time is up, the input is a charger" :
			 "no input on CHGIN");
	power_supply_changed(chg->psy);
}

struct max77779_battery_temp {
	const char *charger;
	int temp;
	bool found;
};

/* The temperature of a supply this charger feeds (the fuel gauge). */
static int max77779_charger_fed_temp(struct power_supply *psy, void *data)
{
	struct max77779_battery_temp *bt = data;
	union power_supply_propval val;
	size_t i;

	if (psy->desc->type != POWER_SUPPLY_TYPE_BATTERY)
		return 0;
	for (i = 0; i < psy->num_supplies; i++) {
		if (strcmp(psy->supplied_from[i], bt->charger))
			continue;
		if (power_supply_get_property(psy, POWER_SUPPLY_PROP_TEMP, &val))
			return 0;
		bt->temp = val.intval;
		bt->found = true;
		return 1;
	}
	return 0;
}

/* The temperature range of a battery at temp, in tenths of a degree. */
static int max77779_charger_range_of(const struct power_supply_battery_info *info,
				     int temp)
{
	if (temp < info->temp_min * 10)
		return MAX77779_TEMP_COLD;
	if (temp < info->temp_alert_min * 10)
		return MAX77779_TEMP_COOL;
	if (temp < info->temp_alert_max * 10)
		return MAX77779_TEMP_NORMAL;
	if (temp < info->temp_max * 10)
		return MAX77779_TEMP_WARM;
	return MAX77779_TEMP_HOT;
}

/*
 * The range for temp, coming from the range prev: a step away from the
 * normal range is taken at the edge, a step back towards it only once temp
 * is MAX77779_TEMP_HYST past the edge, so a battery that sits at an edge
 * does not switch at every poll.
 */
static int max77779_charger_range(const struct power_supply_battery_info *info,
				  int prev, int temp)
{
	int range = max77779_charger_range_of(info, temp);

	if (prev < 0 || range == prev)
		return range;
	if (prev < MAX77779_TEMP_NORMAL && range > prev)
		return max(prev, max77779_charger_range_of(info, temp - MAX77779_TEMP_HYST));
	if (prev > MAX77779_TEMP_NORMAL && range < prev)
		return min(prev, max77779_charger_range_of(info, temp + MAX77779_TEMP_HYST));
	return range;
}

/* The charge voltage for a range, or 0 when it must not charge at all. */
static int max77779_charger_cv_for(struct max77779_charger *chg, int range)
{
	const struct power_supply_battery_info *info = chg->info;
	int max_uv = info->constant_charge_voltage_max_uv;

	switch (range) {
	case MAX77779_TEMP_COOL:
		return info->alert_low_temp_charge_voltage_uv > 0 ?
		       min(info->alert_low_temp_charge_voltage_uv, max_uv) :
		       min(MAX77779_CV_ALERT_UV, max_uv);
	case MAX77779_TEMP_NORMAL:
		return max_uv;
	case MAX77779_TEMP_WARM:
		return info->alert_high_temp_charge_voltage_uv > 0 ?
		       min(info->alert_high_temp_charge_voltage_uv, max_uv) :
		       min(MAX77779_CV_ALERT_UV, max_uv);
	default:
		return 0;
	}
}

/* Hold charging off, or let it go, as the temperature asks; under lock. */
static bool max77779_charger_temp_hold(struct max77779_charger *chg, bool stop)
{
	if (stop == chg->too_hot_or_cold)
		return true;
	/*
	 * Leaving the hold goes back to what userspace asked for. While the
	 * boost sources VBUS, or an OTG session a reset cut short is still
	 * open, the mode is theirs: they put back the idle mode, which follows
	 * too_hot_or_cold, when they end.
	 */
	chg->too_hot_or_cold = stop;
	if (!chg->otg && !chg->otg_left &&
	    max77779_charger_set_mode(chg, max77779_charger_idle_mode(chg))) {
		chg->too_hot_or_cold = !stop;
		return false;
	}
	return true;
}

static void max77779_charger_update_cv(struct max77779_charger *chg)
{
	struct max77779_battery_temp bt = { .charger = chg->psy->desc->name };
	int range, uv;
	bool stop;

	if (!chg->info)
		return;
	power_supply_for_each_psy(&bt, max77779_charger_fed_temp);

	guard(mutex)(&chg->lock);
	if (!bt.found) {
		/*
		 * Before the first reading the bootloader's voltage is in place.
		 * After it, the voltage is ours and nothing watches the
		 * temperature: hold charging off, in the range already set,
		 * until a reading comes back.
		 */
		if (chg->temp_range < 0)
			return;
		if (!max77779_charger_temp_hold(chg, true))
			return;
		if (!chg->temp_missed)
			dev_warn(chg->dev, "no battery temperature: charging stopped until it is back\n");
		chg->temp_missed = true;
		return;
	}
	if (chg->temp_missed)
		dev_info(chg->dev, "battery temperature back: %d.%d C\n",
			 bt.temp / 10, abs(bt.temp % 10));
	chg->temp_missed = false;

	range = max77779_charger_range(chg->info, chg->temp_range, bt.temp);
	uv = max77779_charger_cv_for(chg, range);
	stop = !uv;
	if (stop != chg->too_hot_or_cold) {
		if (!max77779_charger_temp_hold(chg, stop))
			return;
		dev_info(chg->dev, "battery at %d.%d C: charging %s\n",
			 bt.temp / 10, abs(bt.temp % 10),
			 stop ? "stopped" : "allowed");
	}
	chg->temp_range = range;
	if (stop)
		return;
	/* the current first, whenever charging is allowed: only then a voltage */
	if (max77779_charger_cap_cc(chg) || uv == chg->cv_uv)
		return;
	if (max77779_charger_write_cv(chg, uv))
		return;
	chg->cv_uv = uv;
	dev_info(chg->dev, "battery at %d.%d C: charge voltage %d uV\n",
		 bt.temp / 10, abs(bt.temp % 10), uv);
}

/*
 * Stop charging (buck only) once the battery's capacity reaches the end
 * threshold, and resume at the level max77779_charger_resume_at() gives.
 * At 100 this reads nothing and writes nothing. A capacity that cannot be
 * read leaves the state as it was.
 */
static void max77779_charger_thresholds(struct max77779_charger *chg)
{
	union power_supply_propval cap;
	struct power_supply *bat;
	bool stop;
	int end, start;

	scoped_guard(mutex, &chg->lock) {
		end = chg->end;
		start = chg->start;
		stop = chg->stopped;
	}
	if (end >= 100 && !stop)
		return;

	if (end >= 100) {
		stop = false;
	} else {
		bat = power_supply_get_by_name(battery_psy);
		if (!bat)
			return;
		if (power_supply_get_property(bat, POWER_SUPPLY_PROP_CAPACITY, &cap)) {
			power_supply_put(bat);
			return;
		}
		power_supply_put(bat);
		stop = stop ? cap.intval > max77779_charger_resume_at(end, start) :
			      cap.intval >= end;
	}

	guard(mutex)(&chg->lock);
	if (stop == chg->stopped)
		return;
	chg->stopped = stop;
	/*
	 * While the boost sources VBUS, or an OTG session a reset cut short
	 * is still open, the mode is theirs: they put back the idle mode,
	 * which follows stopped, when they end. A failed write is tried again
	 * at the next poll.
	 */
	if (!chg->otg && !chg->otg_left &&
	    max77779_charger_set_mode(chg, max77779_charger_idle_mode(chg))) {
		chg->stopped = !stop;
		return;
	}
	dev_info(chg->dev, "charging %s at the %d%% threshold\n",
		 stop ? "stopped" : "resumed", stop ? end : max77779_charger_resume_at(end, start));
	power_supply_changed(chg->psy);
}

/* Tell the gauge and userspace when the input or the charge state changes. */
static void max77779_charger_poll(struct work_struct *work)
{
	struct max77779_charger *chg =
		container_of(to_delayed_work(work), struct max77779_charger, poll);
	unsigned int ok = 0, dtls = 0, now;

	max77779_charger_thresholds(chg);
	max77779_charger_update_cv(chg);

	if (!regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok) &&
	    !regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls)) {
		if (READ_ONCE(chg->otg_left))
			max77779_charger_end_left_otg(chg,
						      ok & MAX77779_INPUT_OK);
		now = (ok & MAX77779_INPUT_OK) << 8 |
		      FIELD_GET(MAX77779_CHG_DTLS, dtls);
		if (now != chg->last) {
			chg->last = now;
			power_supply_changed(chg->psy);
		}
		/* A re-detection resets CHGIN_ILIM to 500 mA. */
		if (ok & MAX77779_CHGIN_OK) {
			scoped_guard(mutex, &chg->lock)
				max77779_charger_apply_ilim(chg);
		}
	}

	queue_delayed_work(system_freezable_wq, &chg->poll,
			   msecs_to_jiffies(MAX77779_POLL_MS));
}

/*
 * Leave the charger charging, as it is normally found, at the voltage the
 * bootloader set.
 */
static void max77779_charger_restore(void *data)
{
	struct max77779_charger *chg = data;

	if (chg->otg)
		regulator_disable(chg->boost);
	if (chg->info && chg->cv_uv && chg->cv_uv != chg->cv_found_uv)
		max77779_charger_write_cv(chg, chg->cv_found_uv);
	if (chg->held || chg->otg || chg->otg_left || chg->too_hot_or_cold ||
	    chg->stopped)
		max77779_charger_set_mode(chg, MAX77779_MODE_CHG_BUCK);
}

static void max77779_charger_cancel_poll(void *data)
{
	struct max77779_charger *chg = data;

	disable_delayed_work_sync(&chg->poll);
}

static int max77779_charger_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	struct regulator_config rcfg = {};
	struct regulator_dev *rdev;
	struct device *dev = &client->dev;
	struct max77779_charger *chg;
	unsigned int mode;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
	chg->temp_range = -1;
	i2c_set_clientdata(client, chg);
	chg->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
	chg->end = 100;
	chg->last = ~0U;
	INIT_DELAYED_WORK(&chg->poll, max77779_charger_poll);

	ret = devm_mutex_init(dev, &chg->lock);
	if (ret)
		return ret;

	chg->map = devm_regmap_init_i2c(client, &max77779_charger_regmap);
	if (IS_ERR(chg->map))
		return PTR_ERR(chg->map);

	ret = regmap_read(chg->map, MAX77779_CHG_CNFG_00, &mode);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the mode\n");
	/*
	 * An inhibit survives a warm reboot (the PMIC stays powered): start
	 * from the mode found, so auto restores charging. Leaving inhibit
	 * always goes back to charging and buck.
	 */
	mode = FIELD_GET(MAX77779_MODE, mode);
	if (mode == MAX77779_MODE_BUCK) {
		chg->held = true;
		chg->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE;
	} else if (mode == MAX77779_MODE_OFF) {
		/*
		 * Standby is what otg_enable() leaves while the boost sources
		 * VBUS, and like an inhibit it survives a warm reset. A reset
		 * that skipped .shutdown with VBUS out ends up here, and
		 * nothing else would write the mode again: no charging from
		 * anything plugged in later, until a cold power-off. So it is
		 * taken for an OTG session cut short, and the poll ends it
		 * (max77779_charger_end_left_otg()).
		 */
		chg->otg_left = true;
		chg->otg_left_until = jiffies +
				      msecs_to_jiffies(MAX77779_OTG_LEFT_MS);
		dev_warn(dev,
			 "found in standby, as a reset during an OTG session leaves it: charging again once CHGIN has no input, or after %u s, the longest an external boost can still be driving it\n",
			 MAX77779_OTG_LEFT_MS / 1000);
	} else if (mode != MAX77779_MODE_CHG_BUCK) {
		dev_warn(dev, "found in mode %#x, not charging and buck\n", mode);
	}

	chg->boost = devm_regulator_get_optional(dev, "otg-boost");
	if (IS_ERR(chg->boost)) {
		if (PTR_ERR(chg->boost) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(chg->boost),
					     "failed to get the OTG boost\n");
		chg->boost = NULL;
	}

	/*
	 * Unwound in reverse: the VBUS regulator gone, poll stopped, supply
	 * gone, then the boost off and charging back, and only then the boost
	 * put.
	 */
	ret = devm_add_action_or_reset(dev, max77779_charger_restore, chg);
	if (ret)
		return ret;

	/* Only needed for the charge voltage control: a failure turns it off. */
	if (max77779_charger_read_cv(chg, &chg->cv_found_uv))
		chg->cv_found_uv = 0;
	chg->cv_uv = chg->cv_found_uv;
	if (!regmap_read(chg->map, MAX77779_CHG_CNFG_08, &mode))
		dev_info(dev, "charge voltage %d uV as found, JEITA %s\n",
			 chg->cv_found_uv,
			 mode & MAX77779_THM1_JEITA_EN ? "on" : "off");

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &max77779_charger_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register the power supply\n");

	/*
	 * Only a battery that gives its full charge voltage and both
	 * temperature ranges, the alert range inside the operating one.
	 */
	if (!power_supply_get_battery_info(chg->psy, &chg->info)) {
		const struct power_supply_battery_info *info = chg->info;

		if (info->constant_charge_voltage_max_uv < 4000000 ||
		    info->constant_charge_voltage_max_uv > 4550000 ||
		    info->temp_min == INT_MIN || info->temp_max == INT_MAX ||
		    info->temp_alert_min == INT_MIN || info->temp_alert_max == INT_MAX ||
		    info->temp_min > info->temp_alert_min ||
		    info->temp_alert_min >= info->temp_alert_max ||
		    info->temp_alert_max > info->temp_max ||
		    info->constant_charge_current_max_ua <= 0 ||
		    !chg->cv_found_uv) {
			dev_warn(dev, "monitored battery incomplete or charge voltage unreadable: charge voltage left as found\n");
			chg->info = NULL;
		}
	}

	/*
	 * Buck only found at probe is also what the temperature hold leaves
	 * after a reset that skipped .shutdown, and taken for an inhibit it
	 * would keep the battery uncharged once it is back in range. With the
	 * charge voltage control on, take it for a temperature hold: the first
	 * poll lifts it if the battery is in range. An inhibit userspace wants
	 * kept across such a reset has to be written again.
	 */
	if (chg->info && chg->held) {
		chg->held = false;
		chg->behaviour = POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO;
		chg->too_hot_or_cold = true;
		dev_info(dev, "found in buck only: taken for a temperature hold\n");
	}

	ret = devm_add_action_or_reset(dev, max77779_charger_cancel_poll, chg);
	if (ret)
		return ret;

	rcfg.dev = dev;
	rcfg.driver_data = chg;
	rdev = devm_regulator_register(dev, &max77779_charger_otg_desc, &rcfg);
	if (IS_ERR(rdev))
		return dev_err_probe(dev, PTR_ERR(rdev),
				     "failed to register the OTG regulator\n");

	/* The port's supply may have registered first: take its limit now. */
	max77779_charger_external_power_changed(chg->psy);

	queue_delayed_work(system_freezable_wq, &chg->poll, 0);
	return 0;
}

/* Don't let an inhibit outlive the system: reboot with charging on. */
static void max77779_charger_shutdown(struct i2c_client *client)
{
	struct max77779_charger *chg = i2c_get_clientdata(client);

	disable_delayed_work_sync(&chg->poll);
	max77779_charger_restore(chg);
}

static const struct of_device_id max77779_charger_of_match[] = {
	{ .compatible = "maxim,max77779-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77779_charger_of_match);

static const struct i2c_device_id max77779_charger_id[] = {
	{ "max77779-charger" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max77779_charger_id);

static struct i2c_driver max77779_charger_driver = {
	.driver = {
		.name = "max77779-charger",
		.of_match_table = max77779_charger_of_match,
	},
	.probe = max77779_charger_probe,
	.shutdown = max77779_charger_shutdown,
	.id_table = max77779_charger_id,
};
module_i2c_driver(max77779_charger_driver);

MODULE_DESCRIPTION("Maxim MAX77779 battery charger status and charge inhibit");
MODULE_LICENSE("GPL");
