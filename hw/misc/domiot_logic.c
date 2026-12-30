/*
 * domIOT: parts that answer the firmware's pins at once, too fast for a message to domIOT
 * and back. License: GPL-2.0-or-later. This file and sdcard.c are the same, line for line
 * after the includes, in domIOT (emulators/common) and in DomIOT-qemu (hw/misc).
 *
 * domIOT describes each part with a "logic_dev" message, again when something changes:
 *   {"type":"hcsr04","trig":9,"echo":10,"echo_ns":5800000}   0: nothing in front of it
 *   {"type":"hx711","sck":3,"dout":2,"value":84213}          24 bits, channel A, gain 128
 *   {"type":"keypad","rows":"09080706","cols":"05040302","pressed":"0012"}
 *                             pins in hex; a pressed key is its row, then its column
 *   {"type":"tm1637","clk":2,"dio":3}
 *   {"type":"pulses","gpio":2,"mhz":75000}                   thousandths of a hertz
 *   {"type":"wave","channel":0,"middle":2047500,"swing":300000,"mhz":50000}
 *                             a sine on an ADC channel, in thousandths of a count of 4095
 * A TM1637 tells what the firmware wrote:
 *   {"msg":"logic","t":...,"type":"tm1637","clk":2,"dio":3,"digits":"3f065b4f0000",
 *    "control":15}            control: bit 3 on, bits 0 to 2 the brightness
 */

#include "qemu/osdep.h"
#include <math.h>
#include "hw/misc/domiot_logic.h"
#include "domiot_host.h"

#define DEVS 16
#define LINES 8                      /* of a keypad, each way */
#define FREE (-1)                    /* the firmware does not drive the pin */

typedef enum { NONE, HCSR04, HX711, KEYPAD, TM1637, PULSES, WAVE } Kind;

typedef struct {
    Kind kind;
    int a, b;                        /* its pins; trig echo, sck dout, clk dio, gpio or channel */
    Timer timer;
    /* hcsr04 */
    int64_t rose, echo_ns;
    bool trig, measuring, echo;
    /* hx711 */
    int32_t value;
    uint32_t sample;
    int count, gain;                 /* clock pulses of this reading; 128, 64 or 32 */
    bool asleep, ready;
    /* keypad */
    int rows, cols;
    int line[2 * LINES];             /* the rows, then the columns */
    uint16_t wired[2 * LINES];       /* the lines that a pressed key joins to this one */
    /* tm1637 */
    bool clock, data, talking, ack;
    int bits, bytes;
    uint8_t shift, command, address, digits[6], control;
    uint8_t told[7];
    bool told_once;
    /* pulses, wave */
    int64_t mhz, last;
    bool high;
    double middle, swing;
} Dev;

static Dev devs[DEVS];
static int8_t master[GPIOS];         /* what the firmware drives: 0, 1 or FREE */
static bool started;

static bool pulled(int gpio)         /* the level of a line with a pull-up */
{
    return master[gpio] != 0;
}

/* --- HC-SR04: a pulse as long as the sound takes to come back ------------------------------- */

#define SOUND_STARTS (450 * US)      /* it sends 8 periods at 40 kHz first */
#define NO_ECHO (38 * MS)

static void hcsr04_fire(void *arg)
{
    Dev *d = arg;

    d->echo = !d->echo;
    pin_drive(d->b, d->echo);
    if (d->echo) {
        timer_set(&d->timer, now_ns() + (d->echo_ns ? d->echo_ns : NO_ECHO));
    } else {
        d->measuring = false;
    }
}

static void hcsr04_edge(Dev *d, int gpio)
{
    bool high = master[gpio] == 1;

    if (high) {
        d->rose = now_ns();
    } else if (d->trig && !d->measuring && now_ns() - d->rose >= 5 * US) {
        d->measuring = true;
        timer_set(&d->timer, now_ns() + SOUND_STARTS);
    }
    d->trig = high;
}

/* --- HX711: 24 bits on a clock that the firmware makes ----------------------------------------- */

#define HX711_SAMPLE (100 * MS)      /* 10 readings a second */
#define HX711_WAKES (400 * MS)
#define HX711_SLEEPS (60 * US)

static void hx711_fire(void *arg)
{
    Dev *d = arg;

    if (d->asleep) {
        return;
    }
    if (master[d->a] == 1) {         /* its clock stayed high: it powers down */
        d->asleep = true;
        d->ready = false;
        pin_drive(d->b, true);
        return;
    }
    d->ready = true;
    d->count = 0;
    pin_drive(d->b, false);
}

static void hx711_edge(Dev *d, int gpio)
{
    if (master[gpio] != 1) {
        if (d->asleep) {
            d->asleep = false;
            d->gain = 128;
            d->count = 0;
            timer_set(&d->timer, now_ns() + HX711_WAKES);
        } else if (d->count >= 25) {
            timer_set(&d->timer, now_ns() + HX711_SAMPLE);
        } else if (d->ready) {
            timer_stop(&d->timer);
        } else {
            timer_set(&d->timer, now_ns() + HX711_SAMPLE);
        }
        return;
    }
    if (d->ready) {
        if (!d->count) {
            int32_t v = d->gain == 128 ? d->value : d->gain == 64 ? d->value / 2 : 0;

            d->sample = (uint32_t)v & 0xFFFFFF;
        }
        d->count++;
        if (d->count <= 24) {
            pin_drive(d->b, d->sample >> (24 - d->count) & 1);
        } else {
            pin_drive(d->b, true);
            d->gain = d->count == 25 ? 128 : d->count == 26 ? 32 : 64;
            d->ready = d->count < 27;
        }
    }
    timer_set(&d->timer, now_ns() + HX711_SLEEPS);
}

/* --- A matrix keypad: each pressed key joins a row and a column -------------------------------- */

static void keypad_update(Dev *d)
{
    int n = d->rows + d->cols;
    uint16_t seen = 0;

    for (int first = 0; first < n; first++) {
        uint16_t group = 1u << first, before = 0;
        bool low = false;

        if (seen >> first & 1) {
            continue;
        }
        while (group != before) {    /* through the other pressed keys too, as in real life */
            before = group;
            for (int i = 0; i < n; i++) {
                group |= group >> i & 1 ? d->wired[i] : 0;
            }
        }
        seen |= group;
        for (int i = 0; i < n; i++) {
            low |= group >> i & 1 && master[d->line[i]] == 0;
        }
        for (int i = 0; i < n; i++) {
            if (group >> i & 1 && master[d->line[i]] == FREE) {
                pin_drive(d->line[i], !low);
            }
        }
    }
}

/* --- TM1637: four or six digits on two wires ------------------------------------------------------- */

static void tm1637_byte(Dev *d)
{
    if (d->bytes++ == 0) {
        d->command = d->shift;
        if (d->shift >> 6 == 3) {
            d->address = d->shift & 7;
        } else if (d->shift >> 6 == 2) {
            d->control = d->shift & 15;
        } else if (d->shift >> 6 == 1) {
            d->gain = d->shift & 4;  /* the address stays where it is */
        }
    } else if (d->command >> 6 == 3) {
        if (d->address < 6) {
            d->digits[d->address] = d->shift;
        }
        d->address += d->gain ? 0 : 1;
    }
}

static void tm1637_tell(Dev *d)
{
    uint8_t now[7];

    memcpy(now, d->digits, 6);
    now[6] = d->control;
    if (d->told_once && !memcmp(now, d->told, 7)) {
        return;
    }
    memcpy(d->told, now, 7);
    d->told_once = true;
    say("{\"msg\":\"logic\",\"t\":%lld,\"type\":\"tm1637\",\"clk\":%d,\"dio\":%d,"
        "\"digits\":\"%02x%02x%02x%02x%02x%02x\",\"control\":%d}", (long long)now_ns(),
        d->a, d->b, now[0], now[1], now[2], now[3], now[4], now[5], now[6]);
}

static void tm1637_edge(Dev *d)
{
    bool clock = pulled(d->a), data = pulled(d->b);

    if (clock && d->clock && data != d->data && !d->ack) {
        d->talking = !data;          /* a start, or a stop */
        d->bits = d->bytes = 0;
        if (data) {
            tm1637_tell(d);
        }
    } else if (d->talking && clock && !d->clock) {
        if (d->bits < 8) {
            d->shift = d->shift >> 1 | (data ? 0x80 : 0);
        }
        d->bits++;
    } else if (d->talking && !clock && d->clock) {
        if (d->bits == 8) {
            tm1637_byte(d);
            d->ack = true;           /* it holds the line for one clock */
        } else if (d->bits == 9) {
            d->bits = 0;
            d->ack = false;
        }
    }
    d->clock = clock;
    d->data = data;
    pin_drive(d->b, data && !d->ack);
}

/* --- Pulses, such as a flow meter's ------------------------------------------------------------------ */

static void pulses_fire(void *arg)
{
    Dev *d = arg;

    if (d->mhz <= 0) {
        return;
    }
    d->high = !d->high;
    d->last = now_ns();
    pin_drive(d->a, d->high);
    timer_set(&d->timer, d->last + 500000000000LL / d->mhz);
}

static void pulses_set(Dev *d, int64_t mhz)
{
    if (mhz == d->mhz) {
        return;
    }
    d->mhz = mhz;
    if (mhz > 0) {
        int64_t at = d->last + 500000000000LL / mhz;

        timer_set(&d->timer, at > now_ns() ? at : now_ns() + 1);
    } else {
        timer_stop(&d->timer);
    }
}

/* --- What the chip asks ------------------------------------------------------------------------------- */

bool logic_on(int gpio)
{
    for (int i = started ? 0 : DEVS; i < DEVS; i++) {
        const Dev *d = &devs[i];

        if (d->kind == NONE || d->kind == PULSES || d->kind == WAVE) {
            continue;
        }
        if (d->kind != KEYPAD && (d->a == gpio || d->b == gpio)) {
            return true;
        }
        for (int j = 0; d->kind == KEYPAD && j < d->rows + d->cols; j++) {
            if (d->line[j] == gpio) {
                return true;
            }
        }
    }
    return false;
}

void logic_master(int gpio, int level)
{
    if (!started || master[gpio] == level) {
        return;
    }
    master[gpio] = level;
    for (int i = 0; i < DEVS; i++) {
        Dev *d = &devs[i];

        if (d->kind == HCSR04 && d->a == gpio) {
            hcsr04_edge(d, gpio);
        } else if (d->kind == HX711 && d->a == gpio) {
            hx711_edge(d, gpio);
        } else if (d->kind == TM1637 && (d->a == gpio || d->b == gpio)) {
            tm1637_edge(d);
        } else if (d->kind == KEYPAD) {
            keypad_update(d);
        }
    }
}

double logic_adc(int channel, double raw)
{
    for (int i = 0; i < DEVS; i++) {
        const Dev *d = &devs[i];

        if (d->kind == WAVE && d->a == channel) {
            double turns = now_ns() / 1e9 * (d->mhz / 1000.0);

            raw = d->middle + d->swing * sin(2 * 3.14159265358979323846 * (turns - floor(turns)));
            return raw < 0 ? 0 : raw > 4095 ? 4095 : raw;
        }
    }
    return raw;
}

/* --- domIOT's message ----------------------------------------------------------------------------------- */

static Dev *found(Kind kind, int a, int b, bool *fresh)
{
    Dev *empty = NULL;

    if (!started) {
        memset(master, FREE, sizeof(master));
        started = true;
    }
    for (int i = 0; i < DEVS; i++) {
        if (devs[i].kind == kind && devs[i].a == a && devs[i].b == b) {
            *fresh = false;
            return &devs[i];
        }
        if (devs[i].kind == NONE && !empty) {
            empty = &devs[i];
        }
    }
    *fresh = true;
    if (empty) {
        empty->kind = kind;
        empty->a = a;
        empty->b = b;
        empty->timer.arg = empty;
    }
    return empty;
}

static const char *keypad_dev(const Json *in)
{
    static Bytes rows, cols, pressed;
    const char *r = json_text(in, "rows"), *c = json_text(in, "cols");
    const char *p = json_text(in, "pressed");
    bool fresh;
    Dev *d;

    if (!r || !c || !bytes_unhex(&rows, r) || !bytes_unhex(&cols, c) || !rows.len || !cols.len
        || rows.len > LINES || cols.len > LINES || !bytes_unhex(&pressed, p ? p : "")) {
        return "logic_dev: a keypad has up to 8 rows and 8 cols, pins in hex, and pressed keys";
    }
    for (size_t i = 0; i < rows.len + cols.len; i++) {
        if (!pin_exists(i < rows.len ? rows.data[i] : cols.data[i - rows.len])) {
            return "logic_dev: this board has no such digital pin";
        }
    }
    for (size_t i = 0; i < pressed.len; i++) {
        if (pressed.data[i] >> 4 >= (int)rows.len || (pressed.data[i] & 15) >= (int)cols.len) {
            return "logic_dev: this keypad has no such key";
        }
    }
    d = found(KEYPAD, rows.data[0], cols.data[0], &fresh);
    if (!d) {
        return "logic_dev: too many parts";
    }
    d->rows = (int)rows.len;
    d->cols = (int)cols.len;
    memset(d->wired, 0, sizeof(d->wired));
    for (int i = 0; i < d->rows + d->cols; i++) {
        d->line[i] = i < d->rows ? rows.data[i] : cols.data[i - d->rows];
    }
    for (size_t i = 0; i < pressed.len; i++) {
        int row = pressed.data[i] >> 4, col = d->rows + (pressed.data[i] & 15);

        d->wired[row] |= 1u << col;
        d->wired[col] |= 1u << row;
    }
    keypad_update(d);
    return NULL;
}

const char *logic_dev(const Json *in)
{
    static const struct {
        const char *type, *a, *b;
        Kind kind;
    } kinds[] = {
        { "hcsr04", "trig", "echo", HCSR04 }, { "hx711", "sck", "dout", HX711 },
        { "tm1637", "clk", "dio", TM1637 }, { "pulses", "gpio", NULL, PULSES },
        { "wave", "channel", NULL, WAVE },
    };
    const char *type = json_text(in, "type");

    if (type && !strcmp(type, "keypad")) {
        return keypad_dev(in);
    }
    for (int i = 0; type && i < LEN(kinds); i++) {
        int64_t a, b;
        bool fresh;
        Dev *d;

        if (strcmp(type, kinds[i].type)) {
            continue;
        }
        a = json_int(in, kinds[i].a, -1);
        b = kinds[i].b ? json_int(in, kinds[i].b, -1) : -1;
        if (kinds[i].kind == WAVE ? a < 0 || a > 63
                                  : !pin_exists(a) || (kinds[i].b && !pin_exists(b))) {
            return "logic_dev: this board has no such pin";
        }
        d = found(kinds[i].kind, a, b, &fresh);
        if (!d) {
            return "logic_dev: too many parts";
        }
        switch (d->kind) {
        case HCSR04:
            d->echo_ns = json_int(in, "echo_ns", 0);
            d->timer.fire = hcsr04_fire;
            if (fresh) {
                pin_drive(b, false);
            }
            break;
        case HX711:
            d->value = json_int(in, "value", 0);
            d->timer.fire = hx711_fire;
            if (fresh) {
                d->gain = 128;
                pin_drive(b, true);
                timer_set(&d->timer, now_ns() + HX711_WAKES);
            }
            break;
        case TM1637:
            if (fresh) {
                d->clock = d->data = true;
                pin_drive(b, true);
            }
            break;
        case PULSES:
            d->timer.fire = pulses_fire;
            if (fresh) {
                pin_drive(a, false);
            }
            pulses_set(d, json_int(in, "mhz", 0));
            break;
        default:
            d->middle = json_int(in, "middle", 0) / 1000.0;
            d->swing = json_int(in, "swing", 0) / 1000.0;
            d->mhz = json_int(in, "mhz", 50000);
        }
        return NULL;
    }
    return "logic_dev: type hcsr04, hx711, keypad, tm1637, pulses or wave";
}
