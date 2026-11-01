/*
 * Host-side test for the subcarrier clustering used by the ESP32 firmware.
 * Build & run: ./build.sh test
 */
#include <stdio.h>
#include <string.h>

#include "../esp32/main/wifeye_cluster.h"

static int failures;

#define CHECK(cond)                                        \
    do {                                                   \
        if (!(cond)) {                                     \
            printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, \
                   #cond);                                 \
            failures++;                                    \
        }                                                  \
    } while (0)

int main(void) {
    int16_t dev[WIFEYE_CLUSTER_MAX_SUB];
    WifeyeClusterResult res;

    /* Quiet band: nothing to report. */
    memset(dev, 0, sizeof(dev));
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 0);
    CHECK(res.dev_sum == 0);

    /* One run of five bins around index 10: one cluster, centred near 10 and
     * scaled to the 0..255 band. */
    memset(dev, 0, sizeof(dev));
    for (int i = 8; i <= 12; i++) dev[i] = 40;
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 1);
    CHECK(res.list[0].width == 5);
    CHECK(res.list[0].energy == 400);
    CHECK(res.list[0].pos > 30 && res.list[0].pos < 50);
    CHECK(res.dev_sum == 5 * 40);

    /* Negative deviations count too (a fade is still movement). */
    memset(dev, 0, sizeof(dev));
    for (int i = 40; i <= 45; i++) dev[i] = -30;
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 1);
    CHECK(res.list[0].energy == 300);

    /* Two runs far apart stay separate, strongest first. */
    memset(dev, 0, sizeof(dev));
    for (int i = 5; i <= 8; i++) dev[i] = 20;
    for (int i = 45; i <= 50; i++) dev[i] = 60;
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 2);
    CHECK(res.list[0].energy == 600);
    CHECK(res.list[1].energy == 200);
    CHECK(res.list[0].pos > res.list[1].pos);

    /* A single bin is noise; a two-bin run is the minimum. */
    memset(dev, 0, sizeof(dev));
    dev[20] = 90;
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 0);
    dev[21] = 90;
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 1);

    /* Holes up to WIFEYE_CLUSTER_GAP bins are bridged; a wider one splits. */
    memset(dev, 0, sizeof(dev));
    for (int i = 10; i <= 15; i++) dev[i] = 50;
    dev[13] = 0;
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 1);
    CHECK(res.list[0].width == 6);
    memset(dev, 0, sizeof(dev));
    for (int i = 10; i <= 15; i++) dev[i] = 50;
    dev[12] = 0;
    dev[13] = 0;
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 1);
    memset(dev, 0, sizeof(dev));
    for (int i = 10; i <= 16; i++) dev[i] = 50;
    dev[12] = 0;
    dev[13] = 0;
    dev[14] = 0;
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 2);

    /* Never more than WIFEYE_CLUSTER_MAX clusters; the weakest is dropped. */
    memset(dev, 0, sizeof(dev));
    for (int k = 0; k < 6; k++) {
        for (int i = 0; i < 3; i++) dev[k * 10 + i] = (int16_t)(10 * (k + 1));
    }
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == WIFEYE_CLUSTER_MAX);
    CHECK(res.list[0].energy == 600);
    CHECK(res.list[WIFEYE_CLUSTER_MAX - 1].energy == 300);

    /* Energy saturates instead of wrapping. */
    memset(dev, 0, sizeof(dev));
    for (int i = 0; i < 64; i++) dev[i] = 30000;
    wifeye_cluster_scan(dev, 64, 10, &res);
    CHECK(res.count == 1);
    CHECK(res.list[0].energy == 1000);

    /* A band longer than WIFEYE_CLUSTER_MAX_SUB is clipped, not overrun. */
    memset(dev, 0, sizeof(dev));
    wifeye_cluster_scan(dev, 255, 10, &res);
    CHECK(res.count == 0);

    if (failures) {
        printf("%d cluster check(s) failed\n", failures);
        return 1;
    }
    printf("cluster: all checks passed\n");
    return 0;
}
