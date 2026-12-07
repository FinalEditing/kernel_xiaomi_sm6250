// SPDX-License-Identifier: GPL-2.0-only
/*
 * drivers/base/power/boeffla_wl_blocker.c
 *
 * Obsidian / Boeffla-Compatible Wakelock Blocker v2.0
 *
 * Sysfs ABI: /sys/class/misc/boeffla_wakelock_blocker/
 *   - wakelock_blocker         (0664, RW): semicolon-separated custom rules
 *   - wakelock_blocker_default (0664, RW): semicolon-separated default rules (empty at boot)
 *   - enabled                  (0664, RW): global enable switch (1/0)
 *   - strict_safety            (0664, RW): protect critical system & FastChargePro locks (1/0)
 *   - debug                    (0664, RW): ratelimited block logging (1/0)
 *   - stats                    (0444, RO): live blocker counters and active rules
 *   - version                  (0444, RO): ABI version string ("1.1.0-obsidian-2.0")
 *   - reset_stats              (0220, WO): write 1 to zero blocked counters
 *   - force_relax              (0220, WO): write wakelock name or "*blocked*" to relax now
 *
 * Hot-path design:
 *   Rules are parsed into an immutable RCU-published snapshot ONLY on sysfs
 *   write, then cached into `ws->blocked` across every registered wakeup_source.
 *   __pm_stay_awake() and pm_wakeup_ws_event() execute only `unlikely(ws->blocked)`
 *   with zero string comparisons and zero lock contention in IRQ context.
 */

#define pr_fmt(fmt) "obsidian_wl_blocker: " fmt

#include <linux/atomic.h>
#include <linux/ctype.h>
#include <linux/device.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/ratelimit.h>
#include <linux/rcupdate.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#include "boeffla_wl_blocker.h"

#define WL_BLOCKER_VERSION		"1.1.0-obsidian-2.0"
#define WL_LIST_MAX_LEN			1024
#define WL_RULE_MAX_LEN			96
#define WL_MAX_RULES			64
#define WL_MIN_WILDCARD_PREFIX		3

struct wl_rule {
	char pattern[WL_RULE_MAX_LEN];
	u16 len;
	bool is_prefix;
};

struct wl_blocker_rules {
	bool enabled;
	bool strict_safety;
	u16 count;
	u16 rejected_critical;
	struct wl_rule rules[];
};

static DEFINE_MUTEX(wl_blocker_mutex);

static char list_wl_custom[WL_LIST_MAX_LEN];
static char list_wl_default[WL_LIST_MAX_LEN];
static bool blocker_enabled = true;
static bool blocker_strict_safety = true;
static bool blocker_debug;

static struct wl_blocker_rules __rcu *active_rules;
static atomic64_t total_blocked_events = ATOMIC64_INIT(0);

/*
 * Critical wakeup sources protected when strict_safety == 1:
 *  - Core Android power/display/input/timer plumbing
 *  - Obsidian FastChargePro (obsidian_chg), PM6150 SMB5, QG fuel gauge,
 *    SMB1398/SMB1390 dual charge pump, step-chg JEITA, and USB-PD policy engine
 */
static const char * const critical_exact_names[] = {
	"PowerManagerService.Display",
	"PowerManagerService.Broadcasts",
	"PowerManagerService.WakeLocks",
	"KeyEvents",
	"gpio-keys",
	"qpnp_pon",
	"power_key",
	"autosleep",
	"eventpoll",
	"alarmtimer",
	"alarm",
	"rtc0",
	"qcom-step-chg",
	"qcom-battery",
	"qcom-chargepump",
	"charge_pump_master",
	"CHG_PLCY_CP_WL",
	"CHG_PLCY_STD_PD_WL",
	"battery",
	"usb",
	"qpnp_fg",
	"bms",
	"chg_wake_lock",
	"deleted",
};

static const char * const critical_substrings[] = {
	"qpnp-smb5",
	"qpnp-qg",
	"qpnp-fg",
	"smb1398",
	"smb1396",
	"smb1390",
	"div2_cp",
	"pm6150_charger",
	"obsidian_chg",
	"qpnp_pon",
	"gpio-keys",
};

bool obsidian_wl_is_critical_name(const char *name)
{
	size_t i;

	if (!name || !name[0])
		return true;

	for (i = 0; i < ARRAY_SIZE(critical_exact_names); i++) {
		if (strcmp(name, critical_exact_names[i]) == 0)
			return true;
	}

	if (strncmp(name, "usbpd", 5) == 0 || strncmp(name, "CHG_PLCY_", 9) == 0)
		return true;

	for (i = 0; i < ARRAY_SIZE(critical_substrings); i++) {
		if (strstr(name, critical_substrings[i]) != NULL)
			return true;
	}

	return false;
}
EXPORT_SYMBOL_GPL(obsidian_wl_is_critical_name);

static bool wl_rule_exists(const struct wl_blocker_rules *set,
			   const char *pat, u16 len, bool is_prefix)
{
	u16 i;

	for (i = 0; i < set->count; i++) {
		if (set->rules[i].is_prefix == is_prefix &&
		    set->rules[i].len == len &&
		    memcmp(set->rules[i].pattern, pat, len) == 0)
			return true;
	}
	return false;
}

static bool wl_is_valid_char(unsigned char c)
{
	return isalnum(c) || c == '_' || c == '-' || c == '.' ||
	       c == ':' || c == '@' || c == ',' || c == '/' ||
	       c == '+' || c == '[' || c == ']' || c == ' ';
}

static void wl_append_rules_from_str(struct wl_blocker_rules *set,
				     const char *src, bool strict)
{
	const char *p = src;

	while (p && *p && set->count < WL_MAX_RULES) {
		const char *sep;
		const char *start;
		const char *end;
		char tok[WL_RULE_MAX_LEN];
		size_t len, i;
		bool is_prefix = false;
		bool valid = true;

		while (*p == ';' || isspace((unsigned char)*p))
			p++;
		if (!*p)
			break;

		sep = strchr(p, ';');
		start = p;
		end = sep ? sep : p + strlen(p);
		p = sep ? sep + 1 : end;

		while (end > start && isspace((unsigned char)*(end - 1)))
			end--;

		len = end - start;
		if (len == 0 || len >= WL_RULE_MAX_LEN)
			continue;

		memcpy(tok, start, len);
		tok[len] = '\0';

		if (tok[len - 1] == '*') {
			is_prefix = true;
			len--;
			tok[len] = '\0';
			if (len < WL_MIN_WILDCARD_PREFIX) {
				set->rejected_critical++;
				continue;
			}
		}

		for (i = 0; i < len; i++) {
			if (!wl_is_valid_char((unsigned char)tok[i])) {
				valid = false;
				break;
			}
		}
		if (!valid)
			continue;

		if (strict && !is_prefix && obsidian_wl_is_critical_name(tok)) {
			set->rejected_critical++;
			pr_warn_ratelimited("refused critical wakelock rule '%s' (strict_safety=1)\n",
					    tok);
			continue;
		}

		if (wl_rule_exists(set, tok, (u16)len, is_prefix))
			continue;

		memcpy(set->rules[set->count].pattern, tok, len + 1);
		set->rules[set->count].len = (u16)len;
		set->rules[set->count].is_prefix = is_prefix;
		set->count++;
	}
}

static int wl_rebuild_rules_locked(void)
{
	struct wl_blocker_rules *new_set;
	struct wl_blocker_rules *old_set;
	size_t alloc_sz = sizeof(*new_set) + WL_MAX_RULES * sizeof(struct wl_rule);

	new_set = kzalloc(alloc_sz, GFP_KERNEL);
	if (!new_set)
		return -ENOMEM;

	new_set->enabled = blocker_enabled;
	new_set->strict_safety = blocker_strict_safety;

	wl_append_rules_from_str(new_set, list_wl_default, blocker_strict_safety);
	wl_append_rules_from_str(new_set, list_wl_custom, blocker_strict_safety);

	old_set = rcu_dereference_protected(active_rules,
					    lockdep_is_held(&wl_blocker_mutex));
	rcu_assign_pointer(active_rules, new_set);
	synchronize_rcu();
	kfree(old_set);

	wakeup_sources_sync_blocker();
	return 0;
}

bool obsidian_wl_should_block(const char *name)
{
	struct wl_blocker_rules *set;
	bool match = false;
	size_t name_len;
	u16 i;

	if (!name || !name[0])
		return false;

	rcu_read_lock();
	set = rcu_dereference(active_rules);
	if (!set || !set->enabled || set->count == 0)
		goto out;

	/*
	 * Always re-check critical status against the concrete wakeup source name
	 * so no prefix wildcard (e.g. "qcom*" or "usb*") can ever block charging,
	 * USB-PD, power keys, or display while strict_safety is active.
	 */
	if (set->strict_safety && obsidian_wl_is_critical_name(name))
		goto out;

	name_len = strlen(name);
	for (i = 0; i < set->count; i++) {
		const struct wl_rule *r = &set->rules[i];

		if (r->is_prefix) {
			if (name_len >= r->len &&
			    memcmp(name, r->pattern, r->len) == 0) {
				match = true;
				break;
			}
		} else {
			if (name_len == r->len &&
			    memcmp(name, r->pattern, r->len) == 0) {
				match = true;
				break;
			}
		}
	}

out:
	rcu_read_unlock();
	return match;
}

void obsidian_wl_account_block(const char *name)
{
	atomic64_inc(&total_blocked_events);
	if (unlikely(READ_ONCE(blocker_debug)))
		pr_info_ratelimited("blocked wakeup source '%s'\n",
				    name ? name : "(null)");
}

static void wl_copy_sanitized_input(char *dst, const char *buf, size_t count)
{
	size_t len = min(count, (size_t)(WL_LIST_MAX_LEN - 1));

	while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r'))
		len--;

	memcpy(dst, buf, len);
	dst[len] = '\0';
}

/* --- Sysfs Attributes --- */

static ssize_t wakelock_blocker_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	ssize_t ret;

	mutex_lock(&wl_blocker_mutex);
	ret = sysfs_emit(buf, "%s\n", list_wl_custom);
	mutex_unlock(&wl_blocker_mutex);
	return ret;
}

static ssize_t wakelock_blocker_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	int rc;

	if (count >= WL_LIST_MAX_LEN)
		return -EINVAL;

	mutex_lock(&wl_blocker_mutex);
	wl_copy_sanitized_input(list_wl_custom, buf, count);
	rc = wl_rebuild_rules_locked();
	mutex_unlock(&wl_blocker_mutex);
	return rc ? rc : (ssize_t)count;
}
static DEVICE_ATTR(wakelock_blocker, 0664,
		   wakelock_blocker_show, wakelock_blocker_store);

static ssize_t wakelock_blocker_default_show(struct device *dev,
					     struct device_attribute *attr,
					     char *buf)
{
	ssize_t ret;

	mutex_lock(&wl_blocker_mutex);
	ret = sysfs_emit(buf, "%s\n", list_wl_default);
	mutex_unlock(&wl_blocker_mutex);
	return ret;
}

static ssize_t wakelock_blocker_default_store(struct device *dev,
					      struct device_attribute *attr,
					      const char *buf, size_t count)
{
	int rc;

	if (count >= WL_LIST_MAX_LEN)
		return -EINVAL;

	mutex_lock(&wl_blocker_mutex);
	wl_copy_sanitized_input(list_wl_default, buf, count);
	rc = wl_rebuild_rules_locked();
	mutex_unlock(&wl_blocker_mutex);
	return rc ? rc : (ssize_t)count;
}
static DEVICE_ATTR(wakelock_blocker_default, 0664,
		   wakelock_blocker_default_show, wakelock_blocker_default_store);

static ssize_t enabled_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	ssize_t ret;

	mutex_lock(&wl_blocker_mutex);
	ret = sysfs_emit(buf, "%d\n", blocker_enabled ? 1 : 0);
	mutex_unlock(&wl_blocker_mutex);
	return ret;
}

static ssize_t enabled_store(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t count)
{
	bool val;
	int rc;

	rc = kstrtobool(buf, &val);
	if (rc)
		return rc;

	mutex_lock(&wl_blocker_mutex);
	if (blocker_enabled != val) {
		blocker_enabled = val;
		rc = wl_rebuild_rules_locked();
	}
	mutex_unlock(&wl_blocker_mutex);
	return rc ? rc : (ssize_t)count;
}
static DEVICE_ATTR(enabled, 0664, enabled_show, enabled_store);

static ssize_t strict_safety_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	ssize_t ret;

	mutex_lock(&wl_blocker_mutex);
	ret = sysfs_emit(buf, "%d\n", blocker_strict_safety ? 1 : 0);
	mutex_unlock(&wl_blocker_mutex);
	return ret;
}

static ssize_t strict_safety_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	bool val;
	int rc;

	rc = kstrtobool(buf, &val);
	if (rc)
		return rc;

	mutex_lock(&wl_blocker_mutex);
	if (blocker_strict_safety != val) {
		blocker_strict_safety = val;
		rc = wl_rebuild_rules_locked();
	}
	mutex_unlock(&wl_blocker_mutex);
	return rc ? rc : (ssize_t)count;
}
static DEVICE_ATTR(strict_safety, 0664, strict_safety_show, strict_safety_store);

static ssize_t debug_show(struct device *dev,
			  struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(blocker_debug) ? 1 : 0);
}

static ssize_t debug_store(struct device *dev,
			   struct device_attribute *attr,
			   const char *buf, size_t count)
{
	bool val;
	int rc;

	rc = kstrtobool(buf, &val);
	if (rc)
		return rc;

	WRITE_ONCE(blocker_debug, val);
	return (ssize_t)count;
}
static DEVICE_ATTR(debug, 0664, debug_show, debug_store);

static ssize_t version_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%s\n", WL_BLOCKER_VERSION);
}
static DEVICE_ATTR_RO(version);

static ssize_t stats_show(struct device *dev,
			  struct device_attribute *attr, char *buf)
{
	struct wl_blocker_rules *set;
	int len = 0;
	u16 i;

	mutex_lock(&wl_blocker_mutex);
	set = rcu_dereference_protected(active_rules,
					lockdep_is_held(&wl_blocker_mutex));

	len += sysfs_emit_at(buf, len, "version=%s\n", WL_BLOCKER_VERSION);
	len += sysfs_emit_at(buf, len, "enabled=%d\n", blocker_enabled ? 1 : 0);
	len += sysfs_emit_at(buf, len, "strict_safety=%d\n",
			     blocker_strict_safety ? 1 : 0);
	len += sysfs_emit_at(buf, len, "active_rules=%u\n",
			     set ? set->count : 0);
	len += sysfs_emit_at(buf, len, "rejected_critical=%u\n",
			     set ? set->rejected_critical : 0);
	len += sysfs_emit_at(buf, len, "total_blocked_events=%lld\n",
			     (long long)atomic64_read(&total_blocked_events));

	if (set) {
		for (i = 0; i < set->count && len < PAGE_SIZE - 128; i++) {
			const struct wl_rule *r = &set->rules[i];

			len += sysfs_emit_at(buf, len, "rule|%s%s\n",
					     r->pattern,
					     r->is_prefix ? "*" : "");
		}
	}

	mutex_unlock(&wl_blocker_mutex);
	return len;
}
static DEVICE_ATTR_RO(stats);

static ssize_t reset_stats_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	bool val;
	int rc;

	rc = kstrtobool(buf, &val);
	if (rc)
		return rc;

	if (val) {
		atomic64_set(&total_blocked_events, 0);
		wakeup_sources_reset_blocked_stats();
	}
	return (ssize_t)count;
}
static DEVICE_ATTR(reset_stats, 0220, NULL, reset_stats_store);

static ssize_t force_relax_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	char target[WL_RULE_MAX_LEN];
	size_t len = min(count, sizeof(target) - 1);
	bool strict;
	int rc;

	while (len > 0 && isspace((unsigned char)buf[len - 1]))
		len--;

	if (len == 0)
		return -EINVAL;

	memcpy(target, buf, len);
	target[len] = '\0';

	mutex_lock(&wl_blocker_mutex);
	strict = blocker_strict_safety;
	mutex_unlock(&wl_blocker_mutex);

	rc = wakeup_sources_force_relax(target, strict);
	if (rc < 0)
		return rc;

	return (ssize_t)count;
}
static DEVICE_ATTR(force_relax, 0220, NULL, force_relax_store);

static struct attribute *wl_blocker_attrs[] = {
	&dev_attr_wakelock_blocker.attr,
	&dev_attr_wakelock_blocker_default.attr,
	&dev_attr_enabled.attr,
	&dev_attr_strict_safety.attr,
	&dev_attr_debug.attr,
	&dev_attr_version.attr,
	&dev_attr_stats.attr,
	&dev_attr_reset_stats.attr,
	&dev_attr_force_relax.attr,
	NULL,
};
ATTRIBUTE_GROUPS(wl_blocker);

static struct miscdevice wl_blocker_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "boeffla_wakelock_blocker",
	.groups = wl_blocker_groups,
};

static int __init obsidian_wl_blocker_init(void)
{
	int rc;

	mutex_lock(&wl_blocker_mutex);
	rc = wl_rebuild_rules_locked();
	mutex_unlock(&wl_blocker_mutex);
	if (rc)
		pr_warn("failed to initialize empty ruleset: %d\n", rc);

	rc = misc_register(&wl_blocker_misc);
	if (rc) {
		pr_err("failed to register boeffla_wakelock_blocker misc device: %d\n",
		       rc);
		return rc;
	}

	pr_info("initialized v%s (strict_safety=1, default list empty)\n",
		WL_BLOCKER_VERSION);
	return 0;
}
late_initcall(obsidian_wl_blocker_init);
