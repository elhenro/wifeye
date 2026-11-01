/*
 * Wifeye - subcarrier clustering.
 *
 * CSI gives one complex sample per subcarrier per frame. A moving reflector
 * changes the multipath sum, and the bins it perturbs most depend on the
 * reflector's path length: two people moving in different places therefore
 * light up different parts of the spectrum. Grouping the perturbed bins into
 * runs is what turns one aggregate "motion" number into a handful of blips.
 *
 * This is band clustering, not angle-of-arrival - no phase calibration, no
 * antenna array. Two movers at similar path length collapse into one run, and
 * a band can hold more movers than WIFEYE_CLUSTER_MAX. Good enough for a display
 * that answers "how many and roughly where", not for counting a crowd.
 *
 * Header-only and free of ESP-IDF headers so the host test can compile it.
 */
#pragma once

#include <stdint.h>

#define WIFEYE_CLUSTER_MAX 4u
#define WIFEYE_CLUSTER_MAX_SUB 64u
#define WIFEYE_CLUSTER_GAP 2u /* bins below threshold a run may bridge */
#define WIFEYE_CLUSTER_MIN_WIDTH 2u /* narrower runs are noise */

typedef struct {
    uint8_t pos; /* 0..255, position across the band */
    uint8_t width; /* subcarriers in the run */
    uint16_t energy; /* mean |deviation| in % * 10, capped at 1000 */
} WifeyeCluster;

typedef struct {
    WifeyeCluster list[WIFEYE_CLUSTER_MAX];
    uint8_t count;
    uint32_t dev_sum; /* sum of |deviation| over all subcarriers */
} WifeyeClusterResult;

/** Group per-subcarrier deviations into runs of movement.
 * dev[i] is the signed deviation of subcarrier i from the baseline in percent;
 * thr is the per-subcarrier threshold. Clusters come back strongest first. */
static inline void wifeye_cluster_scan(
    const int16_t* dev,
    uint8_t n,
    uint16_t thr,
    WifeyeClusterResult* out) {
    uint16_t absdev[WIFEYE_CLUSTER_MAX_SUB];

    out->count = 0;
    out->dev_sum = 0;
    if (n > WIFEYE_CLUSTER_MAX_SUB) n = WIFEYE_CLUSTER_MAX_SUB;

    for (uint8_t i = 0; i < n; i++) {
        uint16_t a = (uint16_t)(dev[i] < 0 ? -dev[i] : dev[i]);
        absdev[i] = a;
        out->dev_sum += a;
    }

    uint8_t i = 0;
    while (i < n) {
        if (absdev[i] < thr) {
            i++;
            continue;
        }

        uint8_t start = i;
        uint8_t last = i;
        uint8_t skip = 0;
        uint32_t wsum = 0; /* sum of deviations, weights the centre */
        uint32_t isum = 0; /* sum of index * deviation */
        uint32_t asum = 0; /* sum of deviations */
        while (i < n) {
            if (absdev[i] >= thr) {
                last = i;
                skip = 0;
                wsum += absdev[i];
                asum += absdev[i];
                isum += (uint32_t)i * absdev[i];
                i++;
            } else if (skip < WIFEYE_CLUSTER_GAP) {
                skip++;
                i++;
            } else {
                break;
            }
        }

        uint8_t width = (uint8_t)(last - start + 1);
        if (width < WIFEYE_CLUSTER_MIN_WIDTH || wsum == 0) continue;

        uint32_t mean = asum / width; /* % deviation averaged over the run */
        uint16_t energy = (uint16_t)(mean * 10);
        if (energy > 1000) energy = 1000;
        uint8_t pos = n > 1 ? (uint8_t)((isum / wsum) * 255u / (uint32_t)(n - 1)) : 0;

        /* Insert by descending energy, dropping the weakest past the cap. */
        uint8_t slot = 0;
        while (slot < out->count && out->list[slot].energy >= energy) slot++;
        if (slot >= WIFEYE_CLUSTER_MAX) continue;

        uint8_t end = out->count < WIFEYE_CLUSTER_MAX ? out->count : (uint8_t)(WIFEYE_CLUSTER_MAX - 1u);
        for (uint8_t k = end; k > slot; k--) out->list[k] = out->list[k - 1];

        out->list[slot].pos = pos;
        out->list[slot].width = width;
        out->list[slot].energy = energy;
        if (out->count < WIFEYE_CLUSTER_MAX) out->count++;
    }
}
