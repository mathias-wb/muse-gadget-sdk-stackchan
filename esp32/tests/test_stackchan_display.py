# Copyright (c) Meta Platforms, Inc. and affiliates.
# Licensed under the Apache License, Version 2.0.
"""Stack-Chan display strip rendering keeps internal DMA RAM small."""
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class StackChanDisplayTest(unittest.TestCase):
    def test_four_row_double_buffered_strips(self):
        board = (ROOT / "components" / "muse" / "boards" /
                 "board_m5stack_stackchan.c").read_text()
        match = re.search(r"(?m)^#define STACKCHAN_DRAW_BUF_HEIGHT (\d+)$", board)
        self.assertIsNotNone(match)
        height = int(match.group(1))
        self.assertEqual(height, 4)

        strip_bytes = 320 * height * 2
        self.assertEqual(strip_bytes, 2560)
        self.assertEqual(2 * (320 * 10 * 2 - strip_bytes), 7680)

        # Both the SPI transaction cap and LVGL's pixel buffer must use the
        # board constant. The BSP symbol cannot express four rows: its range
        # starts at ten, so using it here would silently clamp the strips.
        self.assertIn(
            ".max_transfer_sz = BSP_LCD_H_RES * STACKCHAN_DRAW_BUF_HEIGHT * sizeof(uint16_t)",
            board,
        )
        self.assertIn(
            ".buffer_size = BSP_LCD_H_RES * STACKCHAN_DRAW_BUF_HEIGHT",
            board,
        )
        self.assertNotRegex(
            board,
            r"\.(?:max_transfer_sz|buffer_size)\s*=.*CONFIG_BSP_LCD_DRAW_BUF_HEIGHT",
        )
        self.assertIn(".double_buffer = true", board)
        self.assertIn(".buff_dma = true", board)
        self.assertIn(".buff_spiram = false", board)

        cfg = (ROOT / "devices" / "sdkconfig.muse-m5stack-stackchan").read_text()
        self.assertRegex(cfg, r"(?m)^CONFIG_BSP_LCD_DRAW_BUF_HEIGHT=10$")
        self.assertRegex(cfg, r"(?m)^CONFIG_BSP_LCD_DRAW_BUF_DOUBLE=y$")


if __name__ == "__main__":
    unittest.main()
