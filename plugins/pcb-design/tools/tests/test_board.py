# SPDX-License-Identifier: AGPL-3.0-only
import itertools
import math
import unittest

from fixtures import X0, Y0, footprint, keepout, make_board, pad
from pcbkit import board
from pcbkit.sexpr import find, find_all, value


def rel(pt):
    """Board coordinates -> millimetres from the board's corner."""
    return round(pt[0] - X0, 4), round(pt[1] - Y0, 4)


class Geometry(unittest.TestCase):
    def test_rotate_is_counter_clockwise_with_y_down(self):
        for deg, want in ((0, (1, 0)), (90, (0, -1)), (180, (-1, 0)), (270, (0, 1))):
            self.assertEqual(board.rotate(1, 0, deg), want)
        x, y = board.rotate(1, 0, 45)
        self.assertAlmostEqual(x, math.sqrt(0.5))
        self.assertAlmostEqual(y, -math.sqrt(0.5))

    def test_pad_of_a_turned_part(self):
        b = make_board(self, footprint("U1", 10, 10, [pad("1", 1, 0, w=1.0, h=0.4)], rot=0))
        u = b.part("U1")
        u.move(rot=90)
        self.assertEqual(rel(u.pad("1").at), (10, 9))
        half = u.pad("1").box                               # the pad turned with the part
        self.assertAlmostEqual(half[0], 0.2)
        self.assertAlmostEqual(half[1], 0.5)
        u.move(x=X0 + 20, y=Y0 + 5)
        self.assertEqual(rel(u.pad("1").at), (20, 4))

    def test_move_survives_saving(self):
        b = make_board(self, footprint("U1", 10, 10, [pad("1", 1, 0)]))
        b.part("U1").move(X0 + 12, Y0 + 8, 180)
        b.save()
        u = board.Board(b.path).part("U1")
        self.assertEqual((rel((u.x, u.y)), u.rot, rel(u.pad("1").at)), ((12, 8), 180, (11, 8)))

    def test_flip_mirrors_pads_and_swaps_layers(self):
        b = make_board(self, footprint("U1", 10, 10, [pad("1", 1, 0.5)], yard=(2, 1)))
        u = b.part("U1")
        u.move(side="B")
        self.assertEqual(u.side, "B")
        self.assertEqual(rel(u.pad("1").at), (11, 9.5))
        self.assertEqual(u.pad("1").layers, ["B.Cu", "B.Mask"])
        self.assertEqual(u.pad("1").copper, "B")
        self.assertEqual(str(value(find(u.node, "fp_rect"), "layer")), "B.CrtYd")
        u.move(side="F")
        self.assertEqual((rel(u.pad("1").at), u.pad("1").layers), ((11, 10.5), ["F.Cu", "F.Mask"]))

    def test_flip_of_a_turned_part_mirrors_top_to_bottom(self):
        b = make_board(self, footprint("U1", 10, 10, [pad("1", 1, 0.5)], rot=90))
        u = b.part("U1")
        was = rel(u.pad("1").at)                            # (10.5, 9)
        self.assertEqual(was, (10.5, 9))
        u.move(side="B")
        self.assertEqual(rel(u.pad("1").at), (10.5, 11))

    def area_points(self, f):
        z = find(f.node, "zone")
        return [rel((float(q[1]), float(q[2]))) for q in find_all(find(find(z, "polygon"), "pts"), "xy")]

    def test_rule_area_of_a_footprint_moves_turns_and_flips_with_it(self):
        area = keepout(11, 10, 12, 12)                      # board coordinates, as KiCad stores them
        b = make_board(self, footprint("U1", 10, 10, [pad("1", 0, 0)], extra=area))
        u = b.part("U1")
        u.move(X0 + 20, Y0 + 15)
        self.assertEqual(self.area_points(u), [(21, 15), (22, 15), (22, 17), (21, 17)])
        u.move(rot=90)
        self.assertEqual(self.area_points(u), [(20, 14), (20, 13), (22, 13), (22, 14)])
        u.move(rot=0)
        u.move(side="B")
        self.assertEqual(self.area_points(u), [(21, 15), (22, 15), (22, 13), (21, 13)])
        self.assertEqual([str(a) for a in find(find(u.node, "zone"), "layers")[1:]], ["B.Cu"])

    def test_courtyard_turns(self):
        b = make_board(self, footprint("U1", 10, 10, [pad("1", 0, 0)], yard=(2, 1), rot=90))
        xs, ys = zip(*(rel(p) for p in b.part("U1").courtyard()))
        self.assertEqual((min(xs), min(ys), max(xs), max(ys)), (9, 8, 11, 12))

    def test_stepped_courtyard_in_convex_pieces(self):
        steps = [(-3, -1), (0, -1), (0, -4), (3, -4), (3, 4), (0, 4), (0, 1), (-3, 1)]          # wide at the antenna
        lines = "\n".join('(fp_line (start %g %g) (end %g %g) (layer "F.CrtYd"))' % (*a, *b) for a, b in zip(steps, steps[1:] + steps[:1]))
        u = make_board(self, footprint("U1", 10, 10, [pad("1", 0, 0)], extra=lines)).part("U1")
        self.assertEqual([sorted(map(rel, p)) for p in u.courtyard_pieces()], [[(7, 9), (7, 11), (10, 9), (10, 11)], [(10, 6), (10, 14), (13, 6), (13, 14)]])
        part = [(X0 + 7, Y0 + 6), (X0 + 9, Y0 + 6), (X0 + 9, Y0 + 8), (X0 + 7, Y0 + 8)]                # in the notch
        self.assertGreater(min(board.convex_gap(part, p) for p in u.courtyard_pieces()), 0.99)
        self.assertLess(board.convex_gap(part, u.courtyard()), 0)

    def test_outline_and_origin(self):
        b = make_board(self, size=(40, 30))
        self.assertEqual(b.origin, (X0, Y0))
        self.assertEqual({rel(p) for p in b.outline}, {(0, 0), (40, 0), (40, 30), (0, 30)})


class PlaceFile(unittest.TestCase):
    def test_parsing(self):
        got = board.read_place("# head\n\nR1 1.5 2\nU1 10 20 90 B lock   # note\nC1 3 4 -45 F\n")
        self.assertEqual(got["R1"], {"x": 1.5, "y": 2.0, "rot": 0.0, "side": "F", "lock": False})
        self.assertEqual(got["U1"], {"x": 10.0, "y": 20.0, "rot": 90.0, "side": "B", "lock": True})
        self.assertEqual((got["C1"]["rot"], list(got)), (-45.0, ["R1", "U1", "C1"]))

    def test_errors_name_the_line(self):
        for text, message in (("R1 1", "line 1"), ("R1 1 2\nR2 a 2", "line 2"), ("R1 1 2 top", "line 1"),
                              ("R1 1 2\nR1 3 4", "placed twice")):
            with self.subTest(text=text), self.assertRaisesRegex(board.BoardError, message):
                board.read_place(text)

    def test_apply_then_dump(self):
        b = make_board(self, footprint("R2", 0, 0, [pad("1", 1, 0)]), footprint("R10", 0, 0, [pad("1", 1, 0)]))
        text = "R2 5 6 90 lock\nR10 7.25 8 B\n"
        board.apply_place(b, board.read_place(text))
        self.assertEqual(rel(b.part("R2").pad("1").at), (5, 5))
        self.assertTrue(b.part("R2").locked)
        self.assertEqual([line.split() for line in board.dump_place(b).splitlines()],
                         [["R2", "5", "6", "90", "lock"], ["R10", "7.25", "8", "0", "B"]])
        with self.assertRaisesRegex(board.BoardError, "no part X1"):
            board.apply_place(b, board.read_place("X1 0 0"))


def legs(path):
    return [(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:])]


def turn(u, v):
    return math.degrees(abs(math.atan2(u[0] * v[1] - u[1] * v[0], u[0] * v[0] + u[1] * v[1])))


class Octilinear(unittest.TestCase):
    def check(self, path, a, b):
        self.assertEqual((path[0], path[-1]), (a, b))
        for dx, dy in legs(path):
            self.assertTrue(abs(dx) < 1e-6 or abs(dy) < 1e-6 or abs(abs(dx) - abs(dy)) < 1e-6, path)
        for u, v in itertools.pairwise(legs(path)):
            self.assertLessEqual(turn(u, v), 45.0001, path)
        self.assertAlmostEqual(sum(math.hypot(*v) for v in legs(path)),
                               abs(abs(b[0] - a[0]) - abs(b[1] - a[1])) + math.sqrt(2) * min(abs(b[0] - a[0]), abs(b[1] - a[1])))

    def test_only_0_45_90_and_shortest(self):
        for x, y in itertools.product((-7, -3, 0, 2, 5), repeat=2):
            if (x, y) != (0, 0):
                with self.subTest(x=x, y=y):
                    self.check(board._octilinear((0, 0), (x, y)), (0, 0), (x, y))

    def test_no_90_degree_corner_where_a_45_one_fits(self):
        # coming from the west, going to (3, 10): start with the diagonal, not straight down
        path = board._octilinear((0, 0), (3, 10), before=(1, 0))
        self.assertLessEqual(turn((1, 0), legs(path)[0]), 45.0001)
        self.check(path, (0, 0), (3, 10))

    def test_leaves_a_pad_along_its_axis(self):
        self.assertEqual(legs(board._octilinear((0, 0), (10, 3), start="x", end="x"))[0][1], 0)
        self.assertEqual(legs(board._octilinear((0, 0), (10, 3), start="x", end="x"))[-1][1], 0)


class Routes(unittest.TestCase):
    FAB = {"via": 0.6, "drill": 0.3}

    def board(self):
        return make_board(
            self,
            footprint("U1", 5, 10, [pad("1", 0, 0.5, "/P"), pad("2", 0, -0.5, "/N")]),
            footprint("J1", 25, 16, [pad("3", 0, 0.5, "/P"), pad("2", 0, -0.5, "/N")]))

    def tracks(self, b, net):
        return [(rel((float(s[1]), float(s[2]))), rel((float(e[1]), float(e[2]))), float(value(n, "width")), str(value(n, "layer")))
                for n in find_all(b.root, "segment") if str(value(n, "net")) == net
                for s, e in [(find(n, "start"), find(n, "end"))]]

    def test_points_vias_and_relative_steps(self):
        b = self.board()
        n, drops = board.apply_routes(b, "/P 0.3 F.Cu U1.1 +5,0 v:B.Cu 20,10.5\ndrop GND +3V3  # planes", self.FAB)
        self.assertEqual(drops, ["GND", "+3V3"])
        self.assertEqual(n, 3)
        self.assertEqual(self.tracks(b, "/P"), [((5, 10.5), (10, 10.5), 0.3, "F.Cu"), ((10, 10.5), (20, 10.5), 0.3, "B.Cu")])
        v = find_all(b.root, "via")[0]
        self.assertEqual((rel((float(find(v, "at")[1]), float(find(v, "at")[2]))), float(value(v, "size"))), ((10, 10.5), 0.6))
        self.assertEqual(str(value(v, "locked")), "yes")

    def test_right_angles_are_cut(self):
        b = self.board()
        board.apply_routes(b, "/P 0.3 F.Cu U1.1 10,10.5 10,16 12,16", self.FAB)
        self.assertEqual(self.tracks(b, "/P"), [((5, 10.5), (9, 10.5), 0.3, "F.Cu"), ((9, 10.5), (10, 11.5), 0.3, "F.Cu"),
                                                ((10, 11.5), (10, 15), 0.3, "F.Cu"), ((10, 15), (11, 16), 0.3, "F.Cu"),
                                                ((11, 16), (12, 16), 0.3, "F.Cu")])

    def test_the_cut_keeps_clear_of_pads(self):
        for x, y in ((9.3, 11.2), (9.8, 10.7)):                      # room for a short cut, room for none
            b = make_board(self, footprint("U1", 5, 10, [pad("1", 0, 0.5, "/P")]), footprint("R1", x, y, [pad("1", 0, 0, "/X", w=0.2, h=0.2)]))
            board.apply_routes(b, "/P 0.2 F.Cu U1.1 10,10.5 10,16", self.FAB)
            path = [s[1] for s in self.tracks(b, "/P")]
            self.assertEqual(path[0], (9.5, 10.5) if x == 9.3 else (10, 10.5))

    def test_two_cuts_that_meet_leave_no_empty_piece(self):
        b = self.board()
        board.apply_routes(b, "/P 0.2 F.Cu 10,10 11,10 11,11 10,11", self.FAB)
        self.assertEqual([s[:2] for s in self.tracks(b, "/P")], [((10, 10), (10.5, 10)), ((10.5, 10), (11, 10.5)), ((11, 10.5), (10.5, 11)), ((10.5, 11), (10, 11))])

    def test_a_corner_where_another_trace_joins_stays(self):
        # at the corner: no cut; on the piece that a cut of 1 mm would take away: a shorter cut, down to there
        for join, end in (("10,10.5", (10, 10.5)), ("9.5,10.5", (9.5, 10.5))):
            b = self.board()
            board.apply_routes(b, "/P 0.3 F.Cu U1.1 10,10.5 10,16\n/P 0.3 F.Cu 9,5 %s" % join, self.FAB)
            self.assertIn(((5, 10.5), end, 0.3, "F.Cu"), self.tracks(b, "/P"), join)

    def test_a_second_run_replaces_the_first(self):
        b = self.board()
        board.apply_routes(b, "/P 0.3 F.Cu U1.1 +5,0", self.FAB)
        board.apply_routes(b, "/P 0.2 F.Cu U1.1 +2,0", self.FAB)
        self.assertEqual(self.tracks(b, "/P"), [((5, 10.5), (7, 10.5), 0.2, "F.Cu")])

    def test_wrong_net_layer_and_form(self):
        for text, message in (("/N 0.2 F.Cu U1.1 +1,0", "is on net /P"), ("/P 0.2 B.Cu U1.1 +1,0", "not on B.Cu"),
                              ("/P 0.2 In1.Cu U1.1 +1,0", "no layer"), ("/P 0.2 F.Cu U1.1", "needs"),
                              ("/P 0.2 F.Cu v 1,1", "via needs"), ("pair /P /N 0.2", "pair NET")):
            with self.subTest(text=text), self.assertRaisesRegex(board.BoardError, message):
                board.apply_routes(self.board(), text, self.FAB)

    PAIR = "pair /P /N 0.2 0.15 F.Cu U1.1 U1.2 8,10 15,10 21,16 J1.3 J1.2"

    def pair(self):
        b = self.board()
        board.apply_routes(b, self.PAIR, self.FAB)
        return self.tracks(b, "/P"), self.tracks(b, "/N")

    def test_pair_keeps_its_distance_and_its_sides(self):
        p, n = self.pair()

        def longest(path, direction):
            legs_ = [(a, z) for a, z, _, _ in path if turn((z[0] - a[0], z[1] - a[1]), direction) < 0.1]
            return max(legs_, key=lambda s: math.dist(*s))
        for direction in ((1, 0), (1, 1)):                  # the centre line: east, then 45 degrees down
            (a0, a1), (b0, _) = longest(p[1:-1], direction), longest(n[1:-1], direction)
            d = (a1[0] - a0[0], a1[1] - a0[1])
            off = (d[0] * (b0[1] - a0[1]) - d[1] * (b0[0] - a0[0])) / math.hypot(*d)
            self.assertAlmostEqual(off, -0.35, places=3)    # width + gap, /N on the left: above, or up right
        self.assertEqual({w for _, _, w, _ in p + n}, {0.2})
        # P's pad is below (larger y) at both ends, so P runs below N
        self.assertEqual((p[0][0], p[-1][1], n[0][0], n[-1][1]), ((5, 10.5), (25, 16.5), (5, 9.5), (25, 15.5)))
        for path in (p, n):
            for (_, z, _, _), (a2, _, _, _) in itertools.pairwise(path):
                self.assertEqual(z, a2)
            for a, z, _, _ in path:
                dx, dy = abs(z[0] - a[0]), abs(z[1] - a[1])
                self.assertTrue(min(dx, dy) < 1e-3 or abs(dx - dy) < 1e-3, (a, z))

    def test_pair_has_no_slivers_or_sharp_corners(self):
        for path in self.pair():
            vectors = [(z[0] - a[0], z[1] - a[1]) for a, z, _, _ in path]
            self.assertGreater(min(math.hypot(*v) for v in vectors), 0.001)
            self.assertLessEqual(max(turn(u, v) for u, v in itertools.pairwise(vectors)), 45.1)


class Config(unittest.TestCase):
    def test_new_board_with_outline_zones_and_keepouts(self):
        cfg = {"size_mm": [20, 10], "zone": [{"net": "GND", "layers": ["B.Cu"]}], "keepout": [{"rect": [1, 2, 3, 4]}],
               "stackup": "2l-1.6"}
        b = board.Board.__new__(board.Board)
        b.root, b.fps = board.new_board(cfg), []
        board.apply_config(b, cfg)
        board.apply_config(b, cfg)                          # again: nothing doubles
        self.assertEqual(b.layers, ["F.Cu", "B.Cu"])
        self.assertEqual(b.zones(), [("GND", ["B.Cu"])])
        self.assertEqual(len(find_all(b.root, "zone")), 2)
        self.assertEqual(b.origin, board.ORIGIN)
        area = next(z for z in find_all(b.root, "zone") if find(z, "keepout"))
        pts = [(q[1] - board.ORIGIN[0], q[2] - board.ORIGIN[1]) for q in find_all(find(find(area, "polygon"), "pts"), "xy")]
        self.assertEqual(pts, [(1, 2), (4, 2), (4, 6), (1, 6)])

    def test_unknown_names(self):
        with self.assertRaisesRegex(board.BoardError, "unknown stackup"):
            board.stackup_of({"stackup": "9l"})
        with self.assertRaisesRegex(board.BoardError, "unknown fab"):
            board.fab_of({"fab": "nobody"})
        self.assertEqual(board.fab_of({"fab": {"track": 0.1}})["track"], 0.1)


if __name__ == "__main__":
    unittest.main()
