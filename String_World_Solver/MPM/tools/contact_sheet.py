"""contact_sheet.py PNG_DIR OUT [cols]: tile the triview_*.png stills (frame order) into one sheet."""
import sys, os, glob, re
from PIL import Image
d, out = sys.argv[1], sys.argv[2]; cols = int(sys.argv[3]) if len(sys.argv) > 3 else 2
files = sorted(glob.glob(os.path.join(d, "triview_*.png")), key=lambda p: int(re.search(r"(\d+)\.png$", p).group(1)))
ims = [Image.open(f) for f in files]; w, h = ims[0].size; sc = 0.5
tw, th = int(w * sc), int(h * sc); rows = (len(ims) + cols - 1) // cols
sheet = Image.new("RGB", (cols * tw, rows * th), (20, 22, 28))
for i, im in enumerate(ims):
    sheet.paste(im.resize((tw, th)), ((i % cols) * tw, (i // cols) * th))
sheet.save(out); print("wrote", out, sheet.size, len(ims), "stills")
