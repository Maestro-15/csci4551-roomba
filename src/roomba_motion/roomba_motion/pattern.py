import numpy as np
from PIL import Image, ImageDraw, ImageFont

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def load_mask(image_path='', text=''):
    if image_path:
        img = Image.open(image_path).convert('L')
    else:
        font = ImageFont.truetype(FONT, 200)
        left, top, right, bottom = ImageDraw.Draw(Image.new('L', (1, 1))).textbbox(
            (0, 0), text, font=font)
        img = Image.new('L', (right - left + 40, bottom - top + 40), 255)
        ImageDraw.Draw(img).text((20 - left, 20 - top), text, font=font, fill=0)
    mask = np.array(img) < 128
    if not mask.any():
        raise ValueError('The pattern has no black pixels to mow')
    rows, cols = np.where(mask)
    return mask[rows.min():rows.max() + 1, cols.min():cols.max() + 1]


class Pattern:
    def __init__(self, mask, size, cx=0.0, cy=0.0):
        self.mask = mask
        h, w = mask.shape
        self.m_per_px = size / max(h, w)
        self.width, self.height = w * self.m_per_px, h * self.m_per_px
        self.left, self.top = cx - self.width / 2, cy + self.height / 2

    def is_black(self, x, y):
        col = int((x - self.left) / self.m_per_px)
        row = int((self.top - y) / self.m_per_px)
        h, w = self.mask.shape
        return 0 <= row < h and 0 <= col < w and bool(self.mask[row, col])

    def rows(self, spacing, run_in=0.3):
        segments, y, left_to_right = [], self.top - spacing / 2, True
        while y > self.top - self.height:
            row = int((self.top - y) / self.m_per_px)
            r0 = max(0, int(row - spacing / 2 / self.m_per_px))
            r1 = min(self.mask.shape[0], int(row + spacing / 2 / self.m_per_px) + 1)
            cols = np.where(self.mask[r0:r1].any(axis=0))[0]
            if cols.size:
                xa = self.left + cols.min() * self.m_per_px - run_in
                xb = self.left + (cols.max() + 1) * self.m_per_px + run_in
                segments.append((xa, y, xb, y) if left_to_right else (xb, y, xa, y))
                left_to_right = not left_to_right
            y -= spacing
        return segments
