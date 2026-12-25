import unittest

from tick import longest, weight


class TickTest(unittest.TestCase):
    def test_costs(self):
        self.assertEqual(weight("vdiv", ""), 14)
        self.assertEqual(weight("vpush", "{d8, d9}"), 5)
        self.assertEqual(weight("ldrd", ""), 3)
        self.assertEqual(weight("pop", "{r4, pc}"), 5)

    def test_branch_call_and_literal(self):
        code = {
            0: ("beq", "0xa"),
            2: ("bl", "0x10"),
            6: ("bl", "0x10"),
            10: ("bx", "lr"),
            16: ("vdiv", "s1, s2, s3"),
            20: ("bx", "lr"),
        }
        self.assertEqual(longest(code, 0, set())[0], 1 + 2 * (3 + 14 + 3) + 3)
        self.assertEqual(longest(code, 0, {16})[0], 6)

    def test_unknown_loop(self):
        with self.assertRaises(ValueError):
            longest({0: ("b", "0x0")}, 0, set())

    def test_missed_ticks(self):
        code = {0: ("ldr", "r0, [r1]"), 2: ("blo", "0x0"), 4: ("bx", "lr")}
        cycles, path = longest(code, 0, set(), latch=2)
        self.assertEqual(cycles, 20 * 2 + 19 * 3 + 1 + 3)
        self.assertEqual(len(path), 41)

    def test_indirect_call(self):
        with self.assertRaises(ValueError):
            longest({0: ("blx", "r2")}, 0, set())

    def test_conditional_return_can_continue(self):
        code = {0: ("pophi", "{r7, pc}"), 2: ("vdiv", ""), 6: ("pop", "{r7, pc}")}
        self.assertEqual(longest(code, 0, set())[0], 1 + 14 + 5)

    def test_bounded_loop_per_call(self):
        code = {0: ("bl", "0xa"), 4: ("bl", "0xa"), 8: ("bx", "lr"),
                10: ("nop", ""), 12: ("bne", "0xa"), 14: ("bx", "lr")}
        self.assertEqual(longest(code, 0, set(), limits={12: 2})[0], 35)
