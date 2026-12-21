// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77779 battery charger: status and charge inhibit.
 *
 * The charger runs under its own (OTP) defaults. This driver reports what
 * it is doing and can stop charging: inhibit-charge puts it in buck-only
 * mode, so the battery is no longer charged and USB powers the system,
 * though with the battery near full the battery still supplies part of the
 * load. The charge thresholds do the same by the battery's capacity.
 * Nothing else is written; the interrupt registers (clear on read)
 * are never read, and the state is polled.
 *
 * Register fields from Google's driver (google-modules/bms at 183509aff980:
 * max77779_charger.c, GPL, and max77779_v20240115_regs.h).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/workqueue.h>

#define MAX77779_CHG_INT_OK		0xb6
#define  MAX77779_CHGIN_OK		BIT(6)
#define  MAX77779_WCIN_OK		BIT(5)
#define  MAX77779_INPUT_OK		(MAX77779_CHGIN_OK | MAX77779_WCIN_OK)
#define MAX77779_CHG_DETAILS_01		0xb8
#define  MAX77779_CHG_DTLS		GENMASK(3, 0)
#define MAX77779_CHG_CNFG_00		0xbc
#define  MAX77779_MODE			GENMASK(3, 0)
#define  MAX77779_MODE_BUCK		0x4
#define  MAX77779_MODE_CHG_BUCK		0x5
#define MAX77779_CHG_CNFG_02		0xbe
#define  MAX77779_CHGCC			GENMASK(5, 0)
#define MAX77779_CHG_CNFG_09		0xc5
#define  MAX77779_CHGIN_ILIM		GENMASK(6, 0)

#define MAX77779_POLL_MS		10000
/* Resume this far below the end threshold when the start threshold is 0 or not below it */
#define MAX77779_RESUME_GAP		5

static char *battery_psy = "max77779-battery";
module_param(battery_psy, charp, 0444);
MODULE_PARM_DESC(battery_psy, "Battery power supply whose capacity the charge thresholds follow");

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
	/* Charging stopped at the end threshold; both thresholds in percent */
	bool stopped;
	int end;
	int start;
};

static bool max77779_charger_readable(struct device *dev, unsigned int reg)
{
	return reg >= MAX77779_CHG_INT_OK && reg <= MAX77779_CHG_CNFG_09;
}

static bool max77779_charger_writeable(struct device *dev, unsigned int reg)
{
	return reg == MAX77779_CHG_CNFG_00;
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

/* Charging resumes at the start threshold, or MAX77779_RESUME_GAP below the end */
static int max77779_charger_resume_at(int end, int start)
{
	return start && start < end ? start : max(end - MAX77779_RESUME_GAP, 0);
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
	else if (chg->held || READ_ONCE(chg->stopped))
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

	if (!(ok & MAX77779_INPUT_OK) || chg->held || READ_ONCE(chg->stopped)) {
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
		ret = regmap_read(chg->map, MAX77779_CHG_INT_OK, &v);
		if (ret)
			return ret;
		val->intval = !!(v & MAX77779_INPUT_OK);
		return 0;
	case POWER_SUPPLY_PROP_STATUS:
		return max77779_charger_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return max77779_charger_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		/* CHGIN_ILIM: 0 off, 1-3 100 mA, then 125 mA in 25 mA steps */
		ret = regmap_read(chg->map, MAX77779_CHG_CNFG_09, &v);
		if (ret)
			return ret;
		v = FIELD_GET(MAX77779_CHGIN_ILIM, v);
		val->intval = !v ? 0 : v < 4 ? 100000 : 125000 + (v - 4) * 25000;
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
		if (hold != chg->held) {
			ret = max77779_charger_set_mode(chg, hold || chg->stopped ?
							MAX77779_MODE_BUCK :
							MAX77779_MODE_CHG_BUCK);
			if (ret)
				return ret;
			chg->held = hold;
		}
		chg->behaviour = val->intval;
	}

	power_supply_changed(chg->psy);
	return 0;
}

static int max77779_charger_property_is_writeable(struct power_supply *psy,
						  enum power_supply_property psp)
{
	return psp == POWER_SUPPLY_PROP_CHARGE_BEHAVIOUR ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_START_THRESHOLD ||
	       psp == POWER_SUPPLY_PROP_CHARGE_CONTROL_END_THRESHOLD;
}

static const enum power_supply_property max77779_charger_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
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
	.charge_behaviours = BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_AUTO) |
			     BIT(POWER_SUPPLY_CHARGE_BEHAVIOUR_INHIBIT_CHARGE),
};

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
	/* A failed write is tried again at the next poll */
	if (max77779_charger_set_mode(chg, stop || chg->held ?
				      MAX77779_MODE_BUCK : MAX77779_MODE_CHG_BUCK))
		return;
	chg->stopped = stop;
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

	if (!regmap_read(chg->map, MAX77779_CHG_INT_OK, &ok) &&
	    !regmap_read(chg->map, MAX77779_CHG_DETAILS_01, &dtls)) {
		now = (ok & MAX77779_INPUT_OK) << 8 |
		      FIELD_GET(MAX77779_CHG_DTLS, dtls);
		if (now != chg->last) {
			chg->last = now;
			power_supply_changed(chg->psy);
		}
	}

	queue_delayed_work(system_freezable_wq, &chg->poll,
			   msecs_to_jiffies(MAX77779_POLL_MS));
}

/* Leave the charger charging, as it is normally found. */
static void max77779_charger_restore(void *data)
{
	struct max77779_charger *chg = data;

	if (chg->held || chg->stopped)
		max77779_charger_set_mode(chg, MAX77779_MODE_CHG_BUCK);
}

static void max77779_charger_cancel_poll(void *data)
{
	struct max77779_charger *chg = data;

	cancel_delayed_work_sync(&chg->poll);
}

static int max77779_charger_probe(struct i2c_client *client)
{
	struct power_supply_config cfg = {};
	struct device *dev = &client->dev;
	struct max77779_charger *chg;
	unsigned int mode;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;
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
	} else if (mode != MAX77779_MODE_CHG_BUCK) {
		dev_warn(dev, "found in mode %#x, not charging and buck\n", mode);
	}

	/* Unwound in reverse: poll stopped, supply gone, then charging back. */
	ret = devm_add_action_or_reset(dev, max77779_charger_restore, chg);
	if (ret)
		return ret;

	cfg.drv_data = chg;
	cfg.fwnode = dev_fwnode(dev);
	chg->psy = devm_power_supply_register(dev, &max77779_charger_desc, &cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "failed to register the power supply\n");

	ret = devm_add_action_or_reset(dev, max77779_charger_cancel_poll, chg);
	if (ret)
		return ret;

	queue_delayed_work(system_freezable_wq, &chg->poll, 0);
	return 0;
}

/* Don't let an inhibit outlive the system: reboot with charging on. */
static void max77779_charger_shutdown(struct i2c_client *client)
{
	struct max77779_charger *chg = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&chg->poll);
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
