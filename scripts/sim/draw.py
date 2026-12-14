"""Draw a CoverageMap as a picture."""
import numpy as np
from PIL import Image, ImageDraw, ImageFont

NEVER_SEEN = (85, 85, 85)
SEEN = (232, 232, 232)
EXPLORED = (125, 200, 125)
OCCUPIED = (15, 15, 15)
DRONE = (25, 80, 220)
PERSON = (235, 130, 20)


def font(size):
    try:
        return ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', size)
    except OSError:
        return ImageFont.load_default()


class Panel:
    """The part of the map inside view = (x0, y0, x1, y1), `scale` pixels per cell."""

    def __init__(self, cmap, view, scale, title):
        g = cmap.grid
        rgb = np.empty(g.shape + (3,), np.uint8)
        rgb[:] = NEVER_SEEN
        rgb[cmap.seen] = SEEN
        rgb[cmap.explored] = EXPLORED
        rgb[cmap.occupied] = OCCUPIED
        ix0, iy0 = (int(v) for v in g.cell(view[0] + 1e-6, view[1] + 1e-6))
        ix1, iy1 = (int(v) for v in g.cell(view[2] - 1e-6, view[3] - 1e-6))
        crop = rgb[iy0:iy1 + 1, ix0:ix1 + 1][::-1]          # north up
        self.image = Image.fromarray(crop).resize((crop.shape[1] * scale, crop.shape[0] * scale), Image.NEAREST)
        self.px_per_m = scale / g.resolution
        self.x0, self.y1 = g.origin_x + ix0 * g.resolution, g.origin_y + (iy1 + 1) * g.resolution
        self.draw = ImageDraw.Draw(self.image)
        self.draw.rectangle((0, 0, 12 + self.draw.textlength(title, font=font(18)), 28), fill=(255, 255, 255))
        self.draw.text((6, 4), title, fill=(0, 0, 0), font=font(18))

    def px(self, x, y):
        return ((x - self.x0) * self.px_per_m, (self.y1 - y) * self.px_per_m)

    def line(self, points, colour=DRONE, width=2):
        if len(points) > 1:
            self.draw.line([self.px(x, y) for x, y in points], fill=colour, width=width)

    def circle(self, x, y, r, colour=PERSON):
        (a, b), (c, d) = self.px(x - r, y + r), self.px(x + r, y - r)
        self.draw.ellipse((a, b, c, d), outline=colour, width=3)

    def drone(self, x, y, yaw, fp=None):
        c, s = np.cos(yaw), np.sin(yaw)

        def body(bx, by):
            return (x + c * bx - s * by, y + s * bx + c * by)

        if fp is not None:
            corners = [body(*p) for p in fp.corners]
            self.line(corners + corners[:1])
        self.draw.polygon([self.px(*body(*p)) for p in ((0.28, 0), (-0.16, 0.16), (-0.16, -0.16))], fill=DRONE)


KEYS = ((NEVER_SEEN, 'not checked'), (SEEN, 'LiDAR: empty'), (EXPLORED, 'camera covered'),
        (OCCUPIED, 'occupied'), (DRONE, 'drone, camera view, path'), (PERSON, 'person'))


def grid_image(panels, columns, header, keys=KEYS):
    """Arrange panels in a grid with a colour key on top."""
    w, h = panels[0].image.size
    rows = (len(panels) + columns - 1) // columns
    gap, top = 8, 74
    out = Image.new('RGB', (columns * w + (columns - 1) * gap, top + rows * h + (rows - 1) * gap), (255, 255, 255))
    d = ImageDraw.Draw(out)
    d.text((6, 6), header, fill=(0, 0, 0), font=font(22))
    x = 6
    for colour, name in keys:
        d.rectangle((x, 44, x + 20, 64), fill=colour, outline=(0, 0, 0))
        d.text((x + 26, 45), name, fill=(0, 0, 0), font=font(17))
        x += 52 + d.textlength(name, font=font(17))
    for i, p in enumerate(panels):
        out.paste(p.image, ((i % columns) * (w + gap), top + (i // columns) * (h + gap)))
    return out
