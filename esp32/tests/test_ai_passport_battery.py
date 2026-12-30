# Copyright (c) Meta Platforms, Inc. and affiliates.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""The AI Passport's fuel gauge: started when it's asleep, left alone when it runs, and 0 mV is no reading.

The board file's own gauge functions, compiled against a CW2017 made of its registers."""

import os
import re
import shlex
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BOARD = ROOT / "components/muse/boards/board_ai_passport.c"
FUNCTIONS = ["gauge_read", "gauge_config", "gauge_wake", "gauge_report", "read_power"]

FAKE = r"""
#include <assert.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "muse_state.h"
#include "esp_err.h"
#define ESP_FAIL (-1)
#define ESP_ERR_NOT_FOUND 0x105
#define pdMS_TO_TICKS(ms) (ms)
#define ESP_LOGI(tag, ...) ((void)(tag), logs++, (void)snprintf(said, sizeof(said), __VA_ARGS__))
#define ESP_LOGW(tag, ...) ((void)(tag), warned++)
#define ESP_RETURN_ON_ERROR(x, tag, ...) do { esp_err_t e_ = (x); if (e_ != ESP_OK) return e_; } while (0)
#define ESP_RETURN_ON_FALSE(x, err, tag, ...) do { if (!(x)) return (err); } while (0)
static const char *TAG = "board";
static char said[160];
static uint8_t flags;
static int logs, warned, now_ms, writes, fails, zero_until;
static uint8_t config, soc, order[16];
static int mv, restarted_ms = -1;
static int token;
static void *s_gauge = &token;

static void vTaskDelay(int ms) { now_ms += ms; }

static esp_err_t i2c_master_transmit(void *dev, const uint8_t *b, size_t n, int timeout)
{
    assert(dev == &token && n == 2 && timeout == 100);
    if (fails) { fails--; return ESP_FAIL; }
    assert(b[0] == 0x08);   /* CONFIG, and nothing else: never the profile (0x10...) or its flag (0x0B) */
    order[writes++] = b[1];
    if (b[1] == 0x30) restarted_ms = now_ms;
    /* Only a restart leaves sleep, and it takes its time. */
    if (b[1] == 0x00) assert(restarted_ms >= 0 && now_ms - restarted_ms >= 20);
    config = b[1];
    return ESP_OK;
}

static esp_err_t i2c_master_transmit_receive(void *dev, const uint8_t *reg, size_t rn, uint8_t *b, size_t n, int timeout)
{
    assert(dev == &token && rn == 1 && timeout == 100);
    if (fails) { fails--; return ESP_FAIL; }
    bool runs = (config & 0xF0) == 0 && now_ms >= zero_until;
    unsigned raw = runs ? (unsigned)(mv * 10000LL / 3125) : 0;
    if (*reg == 0x08 && n == 1) b[0] = config;
    else if (*reg == 0x0B && n == 1) b[0] = flags;
    else if (*reg == 0x04 && n == 1) b[0] = runs ? soc : 0;
    else if (*reg == 0x02 && n == 2) { b[0] = raw >> 8; b[1] = raw & 0xFF; }
    else assert(!"an unknown register");
    return ESP_OK;
}
"""

MAIN = r"""
static void gauge(uint8_t c, int v, uint8_t pct)
{
    config = c; mv = v; soc = pct;
    writes = warned = fails = now_ms = zero_until = 0; restarted_ms = -1;
}

static void reads(int pct, int volts)
{
    muse_power_t p = { .battery_pct = 55 };
    assert(read_power(&p) == ESP_OK);
    assert(p.battery_pct == pct && p.battery_mv >= volts - 1 && p.battery_mv <= volts);
    assert(p.battery_pct_unknown == (pct < 0) && !p.usb && !p.charging);
    assert(muse_power_real_battery(&p));   /* a battery there all along: the screen and radio rest as on one */
}

static void says(const char *want)
{
    if (logs != 1 || strcmp(said, want)) {
        fprintf(stderr, "%d lines, the last: %s\n", logs, said);
        exit(1);
    }
}

int main(int argc, char **argv)
{
    /* One line a boot, so each is a run of its own. */
    assert(argc == 2);
    switch (atoi(argv[1])) {
    case 1:   /* asleep, and slow to its first voltage */
        gauge(0xF0, 3900, 71); flags = 0x87; zero_until = 500;
        gauge_wake(); reads(-1, 0); assert(!logs);
        now_ms = 500; reads(71, 3900);
        says("CW2017 config 0xf0 at boot, 0x00 now: 3900 mV, 71%, cell profile written");
        for (int i = 0; i < 9; i++) reads(71, 3900);
        assert(logs == 1);
        return 0;
    case 2:   /* running all along, and never a voltage: said on the fifth reading, then no more */
        gauge(0x00, 0, 0); flags = 0x14;
        gauge_wake();
        for (int i = 0; i < 4; i++) reads(-1, 0);
        assert(!logs);
        for (int i = 0; i < 9; i++) reads(-1, 0);
        says("CW2017 config 0x00 at boot, 0x00 now: 0 mV, 0%, cell profile not written");
        return 0;
    case 3:   /* no cell profile in it: the voltage, 0 % at first, then a number that is none; never an empty battery */
        gauge(0xF0, 4214, 0); flags = 0x14;
        gauge_wake(); reads(-1, 4213);
        says("CW2017 config 0xf0 at boot, 0x00 now: 4213 mV, 0%, cell profile not written");
        soc = 254; reads(-1, 4213);
        return 0;
    default: break;
    }

    /* Asleep: 0 mV and 0 % before, the cell's own after. */
    gauge(0xF0, 3900, 71);
    reads(-1, 0);
    gauge_wake();
    assert(writes == 2 && order[0] == 0x30 && order[1] == 0x00 && !warned);
    reads(71, 3900);

    /* Running, whatever its reserved bits say: not one write. */
    gauge(0x00, 3900, 71); gauge_wake(); assert(!writes && !warned);
    gauge(0x05, 3900, 71); gauge_wake(); assert(!writes && !warned);
    /* A restart cut off halfway (a reset between the two writes). */
    gauge(0x30, 3900, 71); gauge_wake(); assert(writes == 2 && config == 0x00);

    /* Its first readings after the start: no percentage yet, then one. */
    gauge(0xF0, 3900, 71); zero_until = 500;
    gauge_wake(); reads(-1, 0); now_ms = 500; reads(71, 3900);

    /* A bus error on any one transfer: tried again. On all of them: said, and no loop. */
    gauge(0xF0, 3900, 71); fails = 1; gauge_wake(); assert(config == 0x00 && !warned);
    gauge(0xF0, 3900, 71); fails = 99; gauge_wake(); assert(config == 0xF0 && warned == 1 && now_ms < 100);

    /* An empty battery is still one; over 100 is still computing. */
    gauge(0x00, 3300, 0); reads(0, 3300);
    gauge(0x00, 3900, 0xFF); reads(-1, 3900);
    gauge(0x00, 4200, 100); reads(100, 4200);
    gauge(0x00, 2499, 40); reads(-1, 2499);
    gauge(0x00, 2501, 1); reads(1, 2501);
    gauge(0x00, 3600, 0); reads(0, 3600);
    gauge(0x00, 3650, 0); reads(-1, 3650);

    s_gauge = NULL;
    muse_power_t p = { 0 };
    assert(read_power(&p) == ESP_ERR_NOT_FOUND);
    puts("ok");
    return 0;
}
"""


class AiPassportBattery(unittest.TestCase):
    def test_gauge(self):
        source = BOARD.read_text()
        defines = "\n".join(re.findall(r"^#define CW_\w+ .*$", source, re.M))
        functions = re.findall(r"^static uint8_t s_gauge_was.*$", source, re.M)
        for name in FUNCTIONS:
            found = re.findall(rf"^static \w+ {name}\([^;]*?\)\n\{{\n.*?^\}}\n", source, re.M | re.S)
            self.assertEqual(len(found), 1, name)
            functions.append(found[0])
        # init() starts it once it's found there, before the first reading.
        self.assertRegex(source, r"s_gauge = NULL;\n    \} else \{\n        gauge_wake\(\);\n    \}\n")
        with tempfile.TemporaryDirectory() as d:
            c, exe = Path(d) / "t.c", Path(d) / "t"
            c.write_text("\n".join([FAKE, defines, *functions, MAIN]))
            subprocess.run([*shlex.split(os.environ.get("CC", "cc")), "-std=gnu11", "-Wall", "-Wextra", "-Werror",
                            "-include", str(ROOT / "tests/host_compat.h"), "-I", str(ROOT / "components/muse"),
                            "-I", str(ROOT / "tests/battery_fakes"), str(c), "-o", str(exe)], check=True)
            for run, says in (("0", "ok\n"), ("1", ""), ("2", ""), ("3", "")):
                out = subprocess.run([str(exe), run], capture_output=True, text=True, check=False)
                self.assertEqual((out.returncode, out.stdout), (0, says), out.stderr)


if __name__ == "__main__":
    unittest.main()
