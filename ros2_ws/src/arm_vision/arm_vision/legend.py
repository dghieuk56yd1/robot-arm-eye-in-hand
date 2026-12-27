"""The strip under the camera picture: what do the marks in it mean, and what is the arm doing?
Drawn with Pillow (comes with YOLO), because OpenCV cannot write Vietnamese letters."""
import cv2
import numpy as np

RED, GREEN, YELLOW, BLUE, WHITE = (0, 0, 255), (0, 255, 0), (0, 200, 255), (255, 200, 0), (255, 255, 255)      # BGR
FONTS = "DejaVuSans.ttf", "NotoSans-Regular.ttf", "LiberationSans-Regular.ttf", "Ubuntu-R.ttf"
ROW, SIZE = 22, 13                                 # px: height of a line, size of the letters


class Legend:
    def __init__(self):
        self.font, self.strips = None, {}
        try:
            from PIL import ImageFont
        except ImportError:
            return                                 # no strip then
        for name in FONTS:
            try:
                self.font = ImageFont.truetype(name, SIZE)
                return
            except OSError:
                continue

    def write(self, strip, words):
        """words: [(x, line, text), ...]"""
        from PIL import Image, ImageDraw
        img = Image.fromarray(strip)
        pen = ImageDraw.Draw(img)
        for x, row, text in words:
            pen.text((x, ROW * row + 3), text, font=self.font, fill=(230, 230, 230))
        return np.array(img)

    def marks(self, width, who):
        """The lines that never change. who: "AI" or "Kalman" expects where the object is going to be"""
        strip = np.full((ROW * 3, width, 3), 40, np.uint8)
        y = [ROW * i + ROW // 2 for i in range(2)]
        cv2.rectangle(strip, (8, y[0] - 6), (26, y[0] + 6), RED, 2)
        cv2.rectangle(strip, (292, y[0] - 6), (310, y[0] + 6), GREEN, 2)
        cv2.drawMarker(strip, (433, y[0]), WHITE, cv2.MARKER_CROSS, 16, 1)
        cv2.circle(strip, (17, y[1]), 7, YELLOW, 2)
        cv2.line(strip, (292, y[1]), (310, y[1]), RED, 1)
        cv2.line(strip, (424, y[1]), (442, y[1]), BLUE, 2)
        return self.write(strip, [(34, 0, "vật đang bám: số, tên, độ tin cậy"), (318, 0, "vật khác"),
                                  (450, 0, "đích: chỗ tay đưa vật tới"), (34, 1, f"chỗ {who} đoán vật sắp tới"),
                                  (318, 1, "còn lệch"), (450, 1, "hướng chai nằm")])

    def under(self, frame, who: str, info: str):
        """The picture with the strip under it. info: a line of text from the arm"""
        if self.font is None:
            return frame
        key = (frame.shape[1], who)
        if key not in self.strips:
            self.strips[key] = self.marks(*key)
        strip = self.strips[key]
        return np.vstack([frame, self.write(strip, [(8, 2, info)]) if info else strip])
