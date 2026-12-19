# turn a pic or some text into rows we can mow

import numpy as np
from PIL import Image, ImageDraw, ImageFont


def draw_word(text):
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', 200)
    # some letters stick out a bit so measure them first
    ruler = ImageDraw.Draw(Image.new('L', (1, 1)))
    left, top, right, bottom = ruler.textbbox((0, 0), text, font=font)
    wiggle_room = 20
    width = right - left + 2 * wiggle_room
    height = bottom - top + 2 * wiggle_room
    doodle_pad = Image.new('L', (width, height), 'white')
    pen = ImageDraw.Draw(doodle_pad)
    origin = (wiggle_room - left, wiggle_room - top)
    pen.text(origin, text, font=font, fill='black')
    return doodle_pad


def load_mask(image_path='', text=''):
    if image_path:
        with Image.open(image_path) as picture:
            image = picture.convert('L')
    else:
        image = draw_word(text)

    # flip the colors so pillow can find the edges of the ink
    ink = image.point(lambda brightness: 255 if brightness < 128 else 0)
    box = ink.getbbox()
    if box is None:
        raise ValueError('The pattern has no black pixels to mow')
    return np.array(ink.crop(box), dtype=bool)


class Pattern:
    def __init__(self, mask, size, cx=0.0, cy=0.0):
        self.mask = mask
        self.rows_px, self.cols_px = mask.shape
        # fit the long side and let the other side scale with it
        self.m_per_px = size / max(self.rows_px, self.cols_px)
        self.width = self.cols_px * self.m_per_px
        self.height = self.rows_px * self.m_per_px
        self.left = cx - self.width / 2
        self.top = cy + self.height / 2

    def pixel_row(self, y):
        # as u go down the pic the row number goes up but y goes down
        return int((self.top - y) / self.m_per_px)

    def is_black(self, x, y):
        row = self.pixel_row(y)
        col = int((x - self.left) / self.m_per_px)
        if row < 0 or row >= self.rows_px:
            return False
        if col < 0 or col >= self.cols_px:
            return False
        return bool(self.mask[row, col])

    def ink_limits(self, y, spacing):
        # find where the ink starts and ends for this pass
        middle = self.pixel_row(y)
        half = spacing / 2 / self.m_per_px
        first = max(0, int(middle - half))
        last = min(self.rows_px - 1, int(middle + half))
        strip = self.mask[first:last + 1]

        # even one black pixel in the strip counts
        inky_cols = np.flatnonzero(strip.any(axis=0))
        if len(inky_cols) == 0:
            return None

        left_edge = self.left + inky_cols[0] * self.m_per_px
        right_edge = self.left + (inky_cols[-1] + 1) * self.m_per_px
        return left_edge, right_edge

    def rows(self, spacing, run_in=0.3):
        zigzag_path = []
        y = self.top - spacing / 2
        bottom = self.top - self.height
        while y > bottom:
            limits = self.ink_limits(y, spacing)
            if limits is not None:
                left, right = limits
                start = left - run_in
                end = right + run_in
                # go back the other way next time and skip blank rows
                if len(zigzag_path) % 2 == 1:
                    start, end = end, start
                zigzag_path.append((start, y, end, y))
            y -= spacing
        return zigzag_path
