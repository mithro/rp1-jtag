/*
 * test_clock.c - Test the clock divider and the TCK that is reported
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rp1_jtag.h"
#include "rp1_jtag_internal.h"
#include <stdio.h>

static int failed;

#define CHECK(cond) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __func__, __LINE__, #cond); \
        failed++; \
    } \
} while (0)

static rp1_jtag_t make(pio_backend_t *be, rp1_jtag_mode_t mode)
{
    return (rp1_jtag_t) {
        .pins = { .tck = 4, .tms = 17, .tdi = 27, .tdo = 22, .srst = -1, .trst = -1 },
        .mode = mode,
        .freq_hz = DEFAULT_FREQ_HZ,
        .instr_per_bit = INSTR_PER_BIT_COUNTED,
        .current_program = PIO_PROG_JTAG_SHIFT,
        .backend = be,
    };
}

/* TCK as the hardware makes it from the divider the backend was given. */
static double tck(const rp1_jtag_t *jtag)
{
    return (double)RP1_PIO_CLK_HZ / jtag->instr_per_bit /
           pio_backend_mock_get_clk_div(jtag->backend);
}

static int shift(rp1_jtag_t *jtag, uint32_t bits)
{
    static const uint8_t tdi[32];
    return pio_shift_run(jtag, false, tdi, NULL, 0, bits);
}

/* What get_freq says is the real TCK of a long run, and never above the request. */
static void test_reported_is_real(void)
{
    static const uint32_t requests[] = {
        1526, 10000, 1000000, 6000000, 7000000, 15000000, 33333333,
        40000000, 60000000, 99999999, 100000000, 150000000, 900000000, UINT32_MAX,
    };
    for (size_t i = 0; i < sizeof(requests) / sizeof(requests[0]); i++) {
        pio_backend_t *be = pio_backend_mock_create();
        rp1_jtag_t jtag = make(be, MODE_JTAG);
        uint32_t hz = requests[i];

        CHECK(rp1_jtag_set_freq(&jtag, hz) == 0);
        uint32_t said = rp1_jtag_get_freq(&jtag);
        CHECK(tck(&jtag) <= hz && tck(&jtag) <= 40e6);

        CHECK(shift(&jtag, 256) == 0);
        CHECK(jtag.current_program == PIO_PROG_JTAG_SHIFT_FAST);
        CHECK(said <= tck(&jtag) && tck(&jtag) < said + 1.0);
        CHECK(said <= hz);
        CHECK(rp1_jtag_get_freq(&jtag) == said);  /* whichever program is loaded */
        pio_backend_destroy(be);
    }
}

static void test_known_values(void)
{
    pio_backend_t *be = pio_backend_mock_create();
    rp1_jtag_t jtag = make(be, MODE_JTAG);

    CHECK(rp1_jtag_set_freq(&jtag, 10000000) == 0);  /* exact: dividers 4 and 10 */
    CHECK(pio_backend_mock_get_clk_div(be) == 4.0f);
    CHECK(rp1_jtag_get_freq(&jtag) == 10000000);
    CHECK(rp1_jtag_set_freq(&jtag, 150000000) == 0);  /* above the highest TCK */
    CHECK(pio_backend_mock_get_clk_div(be) == 1.0f);
    CHECK(rp1_jtag_get_freq(&jtag) == 100000000);
    pio_backend_destroy(be);

    be = pio_backend_mock_create();
    jtag = make(be, MODE_LOOPBACK);  /* has no fast program */
    CHECK(rp1_jtag_set_freq(&jtag, 150000000) == 0);
    CHECK(rp1_jtag_get_freq(&jtag) == 40000000);
    pio_backend_destroy(be);
}

/* Too slow for the fast program: long runs use the other one. */
static void test_slow(void)
{
    pio_backend_t *be = pio_backend_mock_create();
    rp1_jtag_t jtag = make(be, MODE_JTAG);

    CHECK(shift(&jtag, 256) == 0);
    CHECK(jtag.current_program == PIO_PROG_JTAG_SHIFT_FAST);
    CHECK(rp1_jtag_set_freq(&jtag, 1000) == 0);
    CHECK(shift(&jtag, 256) == 0);
    CHECK(jtag.current_program == PIO_PROG_JTAG_SHIFT);
    CHECK(tck(&jtag) == 1000.0);
    CHECK(rp1_jtag_get_freq(&jtag) == 1000);

    CHECK(rp1_jtag_set_freq(&jtag, 611) == 0);
    CHECK(rp1_jtag_get_freq(&jtag) <= 611);
    CHECK(rp1_jtag_set_freq(&jtag, 610) == RP1_JTAG_ERR_PARAM);
    CHECK(rp1_jtag_set_freq(&jtag, 0) == RP1_JTAG_ERR_PARAM);
    CHECK(rp1_jtag_get_freq(&jtag) == 610);  /* still the request of 611 */
    pio_backend_destroy(be);
}

int main(void)
{
    test_reported_is_real();
    test_known_values();
    test_slow();
    printf("clock: %s\n", failed ? "FAILED" : "all passed");
    return failed != 0;
}
