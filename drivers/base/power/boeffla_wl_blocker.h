/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Obsidian / Boeffla-Compatible Wakelock Blocker v2.0
 *
 * Lock-free RCU rule engine with O(1) per-wakeup_source bitfield caching,
 * optional trailing '*' prefix wildcard matching, and built-in critical
 * safety protection (including Obsidian FastChargePro / PM6150 / USB-PD).
 */

#ifndef _LINUX_BOEFFLA_WL_BLOCKER_H
#define _LINUX_BOEFFLA_WL_BLOCKER_H

#include <linux/types.h>

#ifdef CONFIG_OBSIDIAN_WAKELOCK_BLOCKER

bool obsidian_wl_is_critical_name(const char *name);
bool obsidian_wl_should_block(const char *name);
void obsidian_wl_account_block(const char *name);

/* Implemented in drivers/base/power/wakeup.c */
void wakeup_sources_sync_blocker(void);
int wakeup_sources_force_relax(const char *target, bool strict_safety);
void wakeup_sources_reset_blocked_stats(void);

#else /* !CONFIG_OBSIDIAN_WAKELOCK_BLOCKER */

static inline bool obsidian_wl_is_critical_name(const char *name)
{
	return false;
}

static inline bool obsidian_wl_should_block(const char *name)
{
	return false;
}

static inline void obsidian_wl_account_block(const char *name) {}

static inline void wakeup_sources_sync_blocker(void) {}

static inline int wakeup_sources_force_relax(const char *target,
					     bool strict_safety)
{
	return 0;
}

static inline void wakeup_sources_reset_blocked_stats(void) {}

#endif /* CONFIG_OBSIDIAN_WAKELOCK_BLOCKER */

#endif /* _LINUX_BOEFFLA_WL_BLOCKER_H */
