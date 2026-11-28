/* hdrdump.c — print the firmware's IMUCAP2 header for a mode, for byte-parity tests.
 *
 * This exists so the C header writer and the Python reference codec can be
 * compared byte for byte in CI. `tests/test_firmware_contract.py` runs this and
 * the codec with the same inputs and diffs the output; without a tool like this
 * the two writers could drift and nothing would notice until a capture from the
 * firmware and one from `make_synthetic` disagreed in the field.
 *
 * Usage:
 *   hdrdump <mode-letter> <device-id> <unix_ns> [--null-provenance]
 *   hdrdump --emit-contract
 *
 * `--null-provenance` passes NULL for mounting/vehicle/firmware/wheel, which is
 * the spec S5.4 "unknown" case: every such key must still appear, as an explicit
 * JSON null.
 * `--emit-contract` dumps the mode table so the Python side can assert every
 * constant it depends on.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "imu_contract.h"
#include "imu_regs.h"

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--emit-contract") == 0) {
        char dump[2048];
        int n = imu_contract_dump(dump, sizeof dump);
        if (n <= 0) {
            fprintf(stderr, "contract dump did not fit\n");
            return 1;
        }
        fwrite(dump, 1, (size_t)n, stdout);
        fputc('\n', stdout);
        return 0;
    }
    if (argc < 4) {
        fprintf(stderr,
                "usage: %s <mode-letter> <device-id> <unix_ns> [--null-provenance]\n"
                "       %s --emit-contract\n",
                argv[0], argv[0]);
        return 2;
    }
    const imu_mode_t *mode = imu_mode_by_letter(argv[1][0]);
    if (mode == NULL) {
        fprintf(stderr, "unknown mode letter %s\n", argv[1]);
        return 2;
    }
    int null_prov = (argc > 4 && strcmp(argv[4], "--null-provenance") == 0);
    const char *mounting = null_prov ? NULL : "chassis, rigid; +X forward, +Y right, +Z down";
    const char *wheel = null_prov ? NULL
                                  : "{\"corner\":\"front-left\",\"count\":4,\"diameter_m\":0.6}";
    const char *vehicle = null_prov ? NULL : "bench rig";
    const char *fw = null_prov ? NULL : "imu_logger 0.1.0+parity";

    char hdr[4096];
    int n = imu_header_json(mode, argv[2], strtoull(argv[3], NULL, 10), mounting, wheel,
                            vehicle, fw, hdr, sizeof hdr);
    if (n <= 0) {
        fprintf(stderr, "header did not fit or the provenance was rejected\n");
        return 1;
    }
    fwrite(hdr, 1, (size_t)n, stdout);
    return 0;
}
