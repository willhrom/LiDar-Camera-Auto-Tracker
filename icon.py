"""Draws icon.png: one person on a dark stage, held in the camera's frame."""
import cairocffi as cairo

S = 1024
surface = cairo.ImageSurface(cairo.FORMAT_ARGB32, S, S)
c = cairo.Context(surface)


def rounded(x, y, w, h, r):
    c.new_sub_path()
    for cx, cy, a in ((x + w - r, y + r, -90), (x + w - r, y + h - r, 0), (x + r, y + h - r, 90), (x + r, y + r, 180)):
        c.arc(cx, cy, r, a * 3.14159265 / 180, (a + 90) * 3.14159265 / 180)
    c.close_path()


def shade(kind, *stops):
    for at, (r, g, b, a) in stops:
        kind.add_color_stop_rgba(at, r / 255, g / 255, b / 255, a)
    return kind


# The booth: nearly black, a little lighter at the top.
rounded(100, 100, 824, 824, 186)
c.clip()
c.set_source(shade(cairo.LinearGradient(0, 100, 0, 924), (0, (43, 50, 57, 1)), (1, (13, 15, 17, 1))))
c.paint()

# The spotlight, from above, and where it falls on the stage floor.
c.move_to(408, 60)
c.line_to(616, 60)
c.line_to(828, 742)
c.line_to(196, 742)
c.close_path()
c.set_source(shade(cairo.LinearGradient(0, 100, 0, 742), (0, (70, 212, 138, 0.62)), (1, (70, 212, 138, 0.20))))
c.fill()
c.save()
c.translate(512, 742)
c.scale(1, 0.24)
c.arc(0, 0, 316, 0, 7)
c.restore()
c.set_source(shade(cairo.LinearGradient(0, 666, 0, 818), (0, (70, 212, 138, 0.95)), (1, (38, 150, 94, 0.95))))
c.fill()

# The person: head and shoulders.
c.set_source_rgb(0.95, 0.97, 0.97)
c.arc(512, 398, 88, 0, 7)
c.fill()
c.move_to(346, 742)
c.curve_to(346, 580, 412, 516, 512, 516)
c.curve_to(612, 516, 678, 580, 678, 742)
c.close_path()
c.fill()

# The camera's frame.
c.set_line_width(34)
c.set_line_cap(cairo.LINE_CAP_ROUND)
c.set_line_join(cairo.LINE_JOIN_ROUND)
c.set_source_rgb(0.95, 0.97, 0.97)
for sx in (-1, 1):
    for sy, y in ((-1, 226), (1, 838)):
        x = 512 + sx * 318
        c.move_to(x - sx * 96, y)
        c.line_to(x - sx * 40, y)
        c.curve_to(x - sx * 10, y, x, y - sy * 10, x, y - sy * 40)
        c.line_to(x, y - sy * 96)
        c.stroke()

# A thin edge, so that it stands out from a dark desktop.
rounded(103, 103, 818, 818, 183)
c.set_line_width(6)
c.set_source_rgba(1, 1, 1, 0.13)
c.stroke()
surface.write_to_png("icon.png")
