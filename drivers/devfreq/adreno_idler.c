// SPDX-License-Identifier: GPL-2.0
/*
 * Author: Park Ju Hyung aka arter97 <qkrwngud825@gmail.com>
 * Adapted for SM6250 Adreno 618 (Obsidian Kernel)
 *
 * Adreno Idler — Efficient idling algorithm for Adreno TZ devfreq governor.
 * Steps Adreno 618 down to minimum active OPP (267 MHz) during sustained light
 * workloads (reading, video, light UI) while immediately yielding full control
 * back to msm_adreno_tz under heavy rendering or gaming.
 */

#include <linux/module.h>
#include <linux/devfreq.h>
#include <linux/msm_adreno_devfreq.h>

/*
 * Threshold ratio (%) below which a long sample is considered light enough
 * to step down without waiting for TZ hysteresis.
 */
static unsigned int downdifferential = 20;
module_param_named(adreno_idler_downdifferential, downdifferential, uint, 0664);

/*
 * Consecutive light-workload polling intervals required before forcing min OPP.
 */
static unsigned int idlewait = 20;
module_param_named(adreno_idler_idlewait, idlewait, uint, 0664);

/*
 * Maximum GPU busy time (us) per sample treated as idle/light workload.
 */
static unsigned long idleworkload = 4000;
module_param_named(adreno_idler_idleworkload, idleworkload, ulong, 0664);

/*
 * Master runtime switch (/sys/module/adreno_idler/parameters/adreno_idler_active).
 */
static bool active = true;
module_param_named(adreno_idler_active, active, bool, 0664);

static unsigned int idlecount;

int adreno_idler(struct devfreq_dev_status *stats, struct devfreq *devfreq,
		 unsigned long *freq)
{
	unsigned long min_freq;
	unsigned int wait_limit;
	unsigned long workload_limit;
	unsigned int down_diff;

	if (!READ_ONCE(active))
		return 0;

	if (!stats || !devfreq || !devfreq->profile ||
	    !devfreq->profile->freq_table || !devfreq->profile->max_state)
		return 0;

	if (!stats->total_time)
		return 0;

	min_freq = devfreq->profile->freq_table[devfreq->profile->max_state - 1];
	workload_limit = READ_ONCE(idleworkload);
	wait_limit = READ_ONCE(idlewait);
	down_diff = READ_ONCE(downdifferential);

	if (stats->busy_time < workload_limit) {
		if (idlecount <= wait_limit)
			idlecount++;

		if (*freq == min_freq)
			return 1;

		if (idlecount >= wait_limit ||
		    (down_diff &&
		     stats->busy_time * 100UL < stats->total_time * down_diff &&
		     idlecount >= (wait_limit >> 1))) {
			*freq = min_freq;
			return 1;
		}
	} else {
		/* Real rendering/gaming load: yield immediately to msm_adreno_tz */
		idlecount = 0;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(adreno_idler);
