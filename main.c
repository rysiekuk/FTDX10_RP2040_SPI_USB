/*
 * FT-710 spectrum SPI -> USB CDC bridge for RP2040-Zero
 *
 *  GPIO0 = MOSI/DATA, GPIO1 = CLK, GPIO2 = CS, 3.3 V logic, ~2 MHz SPI clock
 *
 *  PIO  : passive SPI slave, 8-bit autopush
 *  DMA  : PIO RX FIFO -> 32 KB ring buffer in RAM (endless, self re-triggering)
 *  CPU  : scans the ring for the 16-byte end marker, assembles 4096-byte frames
 *  USB  : each valid frame is sent unmodified (raw 4096 bytes) over CDC
 *
 * Build modes (set below):
 *   MODE_DIAG   1 : prints pin activity / byte counter as text once per second
 *               0 : normal bridge, sends raw 4096-byte frames
 */
#define MODE_DIAG 0   /* 0 = bridge (binary frames over USB CDC), 5 = CS-framing check (text), 1/3/4 = older diagnostics */

/* The FT-710 bus sends zeros in bytes 4080..4095. With INJECT_MARKER=1 the bridge writes the
 * 16-byte end marker FF 01 EE 01 ... there (only if those bytes are all zero) so the PC side
 * can resynchronise on it. Set to 0 to forward the frame completely untouched. */
#define INJECT_MARKER 1

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/stdio_usb.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "spi_rx.pio.h"
#include "la_capture.pio.h"

#define PIN_MOSI   0
#define PIN_CLK    1
#define PIN_CS     2

#define FRAME_SIZE   4096
#define MARKER_LEN   16

#define RING_BITS    15
#define RING_SIZE    (1u << RING_BITS)          /* 32 KB */
#define RING_MASK    (RING_SIZE - 1u)

static const uint8_t MARKER[MARKER_LEN] = {
    0xFF, 0x01, 0xEE, 0x01, 0xFF, 0x01, 0xEE, 0x01,
    0xFF, 0x01, 0xEE, 0x01, 0xFF, 0x01, 0xEE, 0x01
};

static uint8_t ring[RING_SIZE] __attribute__((aligned(RING_SIZE)));
static uint8_t frame[FRAME_SIZE];
static const uint32_t ring_base_addr = (uint32_t)(uintptr_t)ring;

static int dma_data_ch, dma_ctrl_ch;

static volatile uint32_t st_frames_ok, st_bad_len, st_overrun, st_dropped_usb;

static void capture_init(void) {
    PIO pio = pio0;
    uint sm = 0;
    uint offset = pio_add_program(pio, &spi_rx_program);
    spi_rx_program_init(pio, sm, offset, PIN_MOSI, PIN_CLK, PIN_CS);

    dma_data_ch = dma_claim_unused_channel(true);
    dma_ctrl_ch = dma_claim_unused_channel(true);

    dma_channel_config c = dma_channel_get_default_config(dma_data_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_dreq(&c, pio_get_dreq(pio, sm, false));
    channel_config_set_ring(&c, true, RING_BITS);
    channel_config_set_chain_to(&c, dma_ctrl_ch);
    dma_channel_configure(dma_data_ch, &c, ring, &pio->rxf[sm], RING_SIZE, false);

    dma_channel_config cc = dma_channel_get_default_config(dma_ctrl_ch);
    channel_config_set_transfer_data_size(&cc, DMA_SIZE_32);
    channel_config_set_read_increment(&cc, false);
    channel_config_set_write_increment(&cc, false);
    dma_channel_configure(dma_ctrl_ch, &cc,
                          &dma_hw->ch[dma_data_ch].al2_write_addr_trig,
                          &ring_base_addr, 1, false);

    dma_channel_start(dma_data_ch);
    pio_sm_set_enabled(pio, sm, true);
}

static inline uint32_t ring_head(void) {
    return ((uint32_t)dma_hw->ch[dma_data_ch].write_addr - ring_base_addr) & RING_MASK;
}

/* ---- frame boundaries from CS: position of the ring write pointer at each CS rise ---- */
#define EVQ 16
static volatile uint32_t ev_pos[EVQ];
static volatile uint32_t ev_wr;

static void cs_irq(uint gpio, uint32_t events) {
    if (gpio == PIN_CS && (events & GPIO_IRQ_EDGE_RISE)) {
        busy_wait_us(30);                    /* let the last byte reach the ring */
        ev_pos[ev_wr & (EVQ - 1)] = ring_head();
        ev_wr++;
    }
}
static void cs_irq_init(void) {
    gpio_set_irq_enabled_with_callback(PIN_CS, GPIO_IRQ_EDGE_RISE, true, &cs_irq);
}

#if MODE_DIAG == 1

int main(void) {
    stdio_init_all();
    capture_init();

    while (!stdio_usb_connected()) sleep_ms(100);
    sleep_ms(500);

    uint32_t tail = ring_head();
    uint32_t total = 0;

    while (true) {
        uint32_t edges[3] = {0, 0, 0}, ones[3] = {0, 0, 0}, samples = 0;
        uint32_t prev = gpio_get_all();
        absolute_time_t end = make_timeout_time_ms(50);
        while (!time_reached(end)) {
            uint32_t now = gpio_get_all();
            uint32_t diff = now ^ prev;
            for (int i = 0; i < 3; i++) {
                if (diff & (1u << i)) edges[i]++;
                if (now & (1u << i)) ones[i]++;
            }
            prev = now;
            samples++;
        }

        uint32_t head = ring_head();
        total += (head - tail) & RING_MASK;
        tail = head;

        printf("bytes=%lu | MOSI(0) edges=%lu high=%lu%% | CLK(1) edges=%lu high=%lu%% | CS(2) edges=%lu high=%lu%%\r\n",
               (unsigned long)total,
               (unsigned long)edges[0], (unsigned long)(ones[0] * 100 / samples),
               (unsigned long)edges[1], (unsigned long)(ones[1] * 100 / samples),
               (unsigned long)edges[2], (unsigned long)(ones[2] * 100 / samples));
        sleep_ms(950);
    }
}

#elif MODE_DIAG == 2

/* Raw stream: every captured byte goes straight to USB, no framing. */
int main(void) {
    stdio_init_all();
    capture_init();
    while (!stdio_usb_connected()) sleep_ms(100);

    uint32_t tail = ring_head();
    while (true) {
        uint32_t head = ring_head();
        bool sent = false;
        while (tail != head) {
            uint32_t n = (head > tail) ? (head - tail) : (RING_SIZE - tail);
            if (n > 512) n = 512;
            stdio_put_string((const char *)&ring[tail], (int)n, false, false);
            tail = (tail + n) & RING_MASK;
            sent = true;
        }
        if (sent) stdio_flush();
        else sleep_ms(1);
    }
}

#elif MODE_DIAG == 3

/* On-device analysis: capture CAP bytes, print them and search for the marker
 * in normal / inverted / LSB-first form at all 8 bit shifts. Text output only. */
#define CAP 8192
static uint8_t cap[CAP], var[CAP], sh[CAP];

static int find_marker(const uint8_t *d, int len) {
    for (int i = 0; i + MARKER_LEN <= len; i++)
        if (d[i] == 0xFF && memcmp(&d[i], MARKER, MARKER_LEN) == 0) return i;
    return -1;
}
static uint8_t rev8(uint8_t b) {
    b = (uint8_t)(((b & 0xF0) >> 4) | ((b & 0x0F) << 4));
    b = (uint8_t)(((b & 0xCC) >> 2) | ((b & 0x33) << 2));
    b = (uint8_t)(((b & 0xAA) >> 1) | ((b & 0x55) << 1));
    return b;
}

int main(void) {
    stdio_init_all();
    capture_init();
    while (!stdio_usb_connected()) sleep_ms(100);
    sleep_ms(500);

    static const char *names[3] = {"normal", "inverted", "LSB-first"};
    uint32_t tail = ring_head();

    while (true) {
        int n = 0;
        while (n < CAP) {
            uint32_t head = ring_head();
            while (tail != head && n < CAP) {
                cap[n++] = ring[tail];
                tail = (tail + 1) & RING_MASK;
            }
            tight_loop_contents();
        }

        printf("---- captured %d bytes\r\nFIRST64:", CAP);
        for (int i = 0; i < 64; i++) printf(" %02X", cap[i]);
        printf("\r\nMID64 :");
        for (int i = 4096; i < 4160; i++) printf(" %02X", cap[i]);
        printf("\r\n");

        printf("SEGMENTS (non-zero data, zero gaps >=16 split): @offset len | first 8 | last 20\r\n");
        {
            int i = 0, shown = 0;
            while (i < CAP && shown < 20) {
                while (i < CAP && cap[i] == 0) i++;
                if (i >= CAP) break;
                int st = i, last = i, zr = 0;
                while (i < CAP) {
                    if (cap[i]) { last = i; zr = 0; }
                    else if (++zr >= 16) break;
                    i++;
                }
                int len = last - st + 1;
                printf("  @%d len %d |", st, len);
                for (int k = 0; k < 8 && k < len; k++) printf(" %02X", cap[st + k]);
                printf(" |");
                for (int k = (len > 20 ? len - 20 : 0); k < len; k++) printf(" %02X", cap[st + k]);
                printf("\r\n");
                shown++;
            }
            if (shown == 0) printf("  (all zero)\r\n");
        }

        int found_any = 0;
        for (int v = 0; v < 3; v++) {
            for (int i = 0; i < CAP; i++) {
                uint8_t b = cap[i];
                if (v == 1) b = (uint8_t)~b;
                if (v == 2) b = rev8(b);
                var[i] = b;
            }
            for (int s = 0; s < 8; s++) {
                for (int i = 0; i < CAP - 1; i++)
                    sh[i] = s ? (uint8_t)((var[i] << s) | (var[i + 1] >> (8 - s))) : var[i];
                int p = find_marker(sh, CAP - 1);
                if (p >= 0) {
                    printf("MARKER: %s, bit-shift %d, byte offset %d\r\n", names[v], s, p);
                    found_any = 1;
                }
            }
        }
        if (!found_any) printf("MARKER: not found in any variant\r\n");
        sleep_ms(200);
    }
}

#elif MODE_DIAG == 4

/* Logic analyser: 20 MHz sampling of GPIO0..2, analysed on the device, text output. */
#define LA_WORDS   4000                 /* 40000 samples = 2 ms */
#define LA_SAMPLES (LA_WORDS * 10)
static uint32_t la_words[LA_WORDS];
static uint8_t  la[LA_SAMPLES];         /* bit0 MOSI, bit1 CLK, bit2 CS */

static void decode_bits(int edge_rising, int max_bytes) {
    /* start at the first clock burst that follows a gap (byte boundary) */
    int nbits = 0, nb = 0, last = -1, started = 0;
    uint32_t acc = 0;
    printf("  bytes:");
    for (int i = 1; i < LA_SAMPLES && nb < max_bytes; i++) {
        int p = (la[i-1] >> 1) & 1, c = (la[i] >> 1) & 1;
        if (!p && c) {                       /* rising edge: used for burst detection */
            int gap = (last < 0) ? 0 : i - last;
            last = i;
            if (!started) { if (gap > 30) started = 1; }
            /* fall through to sampling below for rising-edge mode */
            if (started && edge_rising) {
                acc = (acc << 1) | (la[i] & 1);
                if (++nbits == 8) { printf(" %02X", (unsigned)(acc & 0xFF)); acc = 0; nbits = 0; nb++; }
            }
        } else if (p && !c) {
            if (started && !edge_rising) {
                acc = (acc << 1) | (la[i] & 1);
                if (++nbits == 8) { printf(" %02X", (unsigned)(acc & 0xFF)); acc = 0; nbits = 0; nb++; }
            }
        }
    }
    printf("\r\n");
}

int main(void) {
    stdio_init_all();
    while (!stdio_usb_connected()) sleep_ms(100);
    sleep_ms(500);

    PIO pio = pio1; uint sm = 0;
    uint off = pio_add_program(pio, &la_capture_program);
    la_capture_program_init(pio, sm, off, 0, 6.25f);     /* 125 MHz / 6.25 = 20 MHz */
    int ch = dma_claim_unused_channel(true);

    while (true) {
        pio_sm_set_enabled(pio, sm, false);
        pio_sm_clear_fifos(pio, sm);
        pio_sm_restart(pio, sm);
        dma_channel_config c = dma_channel_get_default_config(ch);
        channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
        channel_config_set_read_increment(&c, false);
        channel_config_set_write_increment(&c, true);
        channel_config_set_dreq(&c, pio_get_dreq(pio, sm, false));
        dma_channel_configure(ch, &c, la_words, &pio->rxf[sm], LA_WORDS, true);
        pio_sm_set_enabled(pio, sm, true);
        dma_channel_wait_for_finish_blocking(ch);
        pio_sm_set_enabled(pio, sm, false);

        for (int w = 0; w < LA_WORDS; w++)
            for (int k = 0; k < 10; k++)
                la[w * 10 + k] = (la_words[w] >> (27 - 3 * k)) & 7;

        /* statistics */
        int rise = 0, fall = 0, rise_m1 = 0, fall_m1 = 0, cs_hi = 0, cs_tr = 0, mosi_tr = 0;
        int last_rise = -1, per_min = 1 << 30, per_max = 0;
        int hi_min = 1 << 30, hi_max = 0, lo_min = 1 << 30, lo_max = 0, last_edge = -1;
        int hr[12] = {0}, hf[12] = {0}, last_fall = -1;
        for (int i = 1; i < LA_SAMPLES; i++) {
            int p = (la[i-1] >> 1) & 1, q = (la[i] >> 1) & 1;
            if (la[i] & 4) cs_hi++;
            if ((la[i] ^ la[i-1]) & 4) cs_tr++;
            if ((la[i] ^ la[i-1]) & 1) {
                mosi_tr++;
                if (last_rise >= 0) { int d = i - last_rise; hr[d > 11 ? 11 : d]++; }
                if (last_fall >= 0) { int d = i - last_fall; hf[d > 11 ? 11 : d]++; }
            }
            if (!p && q) {
                rise++; rise_m1 += la[i] & 1;
                if (last_rise >= 0) { int d = i - last_rise; if (d < per_min) per_min = d; if (d > per_max) per_max = d; }
                last_rise = i;
                if (last_edge >= 0) { int d = i - last_edge; if (d < lo_min) lo_min = d; if (d > lo_max) lo_max = d; }
                last_edge = i;
            } else if (p && !q) {
                fall++; fall_m1 += la[i] & 1; last_fall = i;
                if (last_edge >= 0) { int d = i - last_edge; if (d < hi_min) hi_min = d; if (d > hi_max) hi_max = d; }
                last_edge = i;
            }
        }
        printf("==== 2 ms @20MHz (1 sample = 50 ns)\r\n");
        printf("CLK rising=%d falling=%d | period min/max=%d/%d samples | high width min/max=%d/%d | low width min/max=%d/%d\r\n",
               rise, fall, per_min, per_max, hi_min, hi_max, lo_min, lo_max);
        printf("MOSI=1 at rising: %d/%d | MOSI=1 at falling: %d/%d | MOSI transitions=%d\r\n",
               rise_m1, rise, fall_m1, fall, mosi_tr);
        printf("MOSI changes, samples after last RISING edge (0..11+):");
        for (int k = 0; k < 12; k++) printf(" %d", hr[k]);
        printf("\r\nMOSI changes, samples after last FALLING edge (0..11+):");
        for (int k = 0; k < 12; k++) printf(" %d", hf[k]);
        printf("\r\n");
        printf("CS high samples=%d/%d | CS transitions=%d\r\n", cs_hi, LA_SAMPLES - 1, cs_tr);
        printf("decode on RISING edge:\r\n");  decode_bits(1, 12);
        printf("decode on FALLING edge:\r\n"); decode_bits(0, 12);

        printf("runs (cs clk mosi x count):");
        int run = 1, shown = 0;
        for (int i = 1; i <= LA_SAMPLES && shown < 40; i++) {
            if (i == LA_SAMPLES || la[i] != la[i-1]) {
                int v = la[i-1];
                printf(" %d%d%dx%d", (v >> 2) & 1, (v >> 1) & 1, v & 1, run);
                shown++; run = 1;
            } else run++;
        }
        printf("\r\n");
        sleep_ms(500);
    }
}

#elif MODE_DIAG == 5

/* CS-framing check: prints the length of every CS-delimited frame. */
int main(void) {
    stdio_init_all();
    capture_init();
    cs_irq_init();
    while (!stdio_usb_connected()) sleep_ms(100);
    sleep_ms(500);

    uint32_t rd = ev_wr, prev = 0;
    bool have = false;
    while (true) {
        while (rd != ev_wr) {
            uint32_t end = ev_pos[rd & (EVQ - 1)];
            rd++;
            if (have) {
                uint32_t len = (end - prev) & RING_MASK;
                printf("frame len=%lu %s | first8:", (unsigned long)len, len == FRAME_SIZE ? "OK" : "BAD");
                for (int k = 0; k < 8; k++) printf(" %02X", ring[(prev + k) & RING_MASK]);
                printf(" | last16:");
                for (int k = 0; k < 16; k++) printf(" %02X", ring[(end - 16 + k) & RING_MASK]);
                printf("\r\n");
            }
            prev = end;
            have = true;
        }
        tight_loop_contents();
    }
}

#else /* normal bridge: frames delimited by CS, raw 4096 bytes over USB CDC */

static void send_frame(const uint8_t *f) {
    if (!stdio_usb_connected()) {
        st_dropped_usb++;
        return;
    }
    stdio_put_string((const char *)f, FRAME_SIZE, false, false);
    stdio_flush();
}

int main(void) {
    stdio_init_all();
    capture_init();
    cs_irq_init();

    uint32_t rd = ev_wr, prev = 0;
    bool have = false;
    while (true) {
        while (rd != ev_wr) {
            uint32_t end = ev_pos[rd & (EVQ - 1)];
            rd++;
            if (ev_wr - rd >= EVQ - 1) { st_overrun++; rd = ev_wr; have = false; break; }
            if (have) {
                uint32_t len = (end - prev) & RING_MASK;
                if (len == FRAME_SIZE) {
                    for (uint32_t k = 0; k < FRAME_SIZE; k++)
                        frame[k] = ring[(prev + k) & RING_MASK];
#if INJECT_MARKER
                    {
                        static const uint8_t zero16[MARKER_LEN] = {0};
                        if (memcmp(&frame[FRAME_SIZE - MARKER_LEN], zero16, MARKER_LEN) == 0)
                            memcpy(&frame[FRAME_SIZE - MARKER_LEN], MARKER, MARKER_LEN);
                    }
#endif
                    st_frames_ok++;
                    send_frame(frame);
                } else {
                    st_bad_len++;
                }
            }
            prev = end;
            have = true;
        }
        tight_loop_contents();
    }
}

#endif
