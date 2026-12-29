"""Draws icon.png: the stage from above, with the camera's view on one person."""
from PIL import Image, ImageDraw

S = 2048
im = Image.new("RGBA", (S, S), (0, 0, 0, 0))
d = ImageDraw.Draw(im)
box = (200, 200, S - 200, S - 200)
d.rounded_rectangle(box, 370, fill="#15181c")
boards = Image.new("RGBA", (S, S), (0, 0, 0, 0))
b = ImageDraw.Draw(boards)
b.rectangle((200, 200, S - 200, 1240), fill="#4a3a2d")
for y in range(330, 1240, 130):
    b.line((200, y, S - 200, y), fill="#5d4a3a", width=10)
b.polygon([(1024, 1980), (640, 420), (1160, 300)], fill="#c08a3f")
mask = Image.new("L", (S, S), 0)
ImageDraw.Draw(mask).rounded_rectangle(box, 370, fill=255)
im.paste(boards, (0, 0), Image.composite(boards.getchannel("A"), Image.new("L", (S, S), 0), mask))
d.ellipse((730, 540, 1090, 900), fill="#f5b04c", outline="#15181c", width=36)
d.ellipse((954, 1420, 1094, 1560), fill="#e6e1d6")
im.resize((1024, 1024), Image.LANCZOS).save("icon.png")
