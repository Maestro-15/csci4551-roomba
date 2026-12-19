import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def load_mask(image_path='', text=''):
    if image_path:
        img = Image.open(image_path).convert('L')
    else:
        font = ImageFont.truetype(FONT, 200)
        # Measure the letters first so the whole word fits on the canvas.
        scratch = Image.new('L', (1, 1))
        left, top, right, bottom = ImageDraw.Draw(scratch).textbbox((0, 0), text, font=font)
        padding = 20
        width = right - left + 2 * padding
        height = bottom - top + 2 * padding
        img = Image.new('L', (width, height), 255)
        origin = (padding - left, padding - top)
        ImageDraw.Draw(img).text(origin, text, font=font, fill=0)

    mask = np.array(img) < 128
    if not mask.any():
        raise ValueError('The pattern has no black pixels to mow')

    # Trim the white border so only the ink counts toward the pattern size.
    rows, cols = np.where(mask)
    top = rows.min()
    bottom = rows.max() + 1
    left = cols.min()
    right = cols.max() + 1
    return mask[top:bottom, left:right]


class Pattern:
    def __init__(self, mask, size, cx=0.0, cy=0.0):
        self.mask = mask
        pixel_height, pixel_width = mask.shape
        self.m_per_px = size / max(pixel_height, pixel_width)
        self.width = pixel_width * self.m_per_px
        self.height = pixel_height * self.m_per_px
        self.left = cx - self.width / 2
        self.top = cy + self.height / 2

    def is_black(self, x, y):
        # Image rows count down from the top. Lawn y increases upwards.
        from_left = x - self.left
        from_top = self.top - y
        col = int(from_left / self.m_per_px)
        row = int(from_top / self.m_per_px)
        height, width = self.mask.shape
        if not (0 <= row < height and 0 <= col < width):
            return False
        return bool(self.mask[row, col])

    def rows(self, spacing, run_in=0.3):
        segments = []
        going_right = True
        y = self.top - spacing / 2
        bottom = self.top - self.height

        while y > bottom:
            # One mower pass covers a strip of pixels on either side of y.
            row = int((self.top - y) / self.m_per_px)
            half_strip_pixels = spacing / 2 / self.m_per_px
            first_row = max(0, int(row - half_strip_pixels))
            stop_row = min(self.mask.shape[0], int(row + half_strip_pixels) + 1)
            strip = self.mask[first_row:stop_row]
            has_ink = strip.any(axis=0)
            ink_cols = np.where(has_ink)[0]

            if ink_cols.size:
                # Drive across the whole word. Switch the blade off between letters.
                left_x = self.left + ink_cols.min() * self.m_per_px - run_in
                right_x = self.left + (ink_cols.max() + 1) * self.m_per_px + run_in
                if going_right:
                    segments.append((left_x, y, right_x, y))
                else:
                    segments.append((right_x, y, left_x, y))
                going_right = not going_right

            y -= spacing
        return segments
