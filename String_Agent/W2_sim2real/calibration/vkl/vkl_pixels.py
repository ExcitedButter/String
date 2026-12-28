"""Check the native raster and frame quality via in-memory JPEGs. No image files."""
import os
os.environ["OPENCV_IO_MAX_IMAGE_PIXELS"] = "1024000"
import cv2 as cv
import numpy as np
import struct, sys, json

def scan(data):
    if not data.startswith(b'\xff\xd8') or not data.endswith(b'\xff\xd9'):
        raise ValueError("incomplete JPEG")
    bgr = cv.imdecode(np.frombuffer(data, np.uint8),cv.IMREAD_COLOR | cv.IMREAD_IGNORE_ORIENTATION)
    if bgr is None or bgr.shape != (800,1280,3):
        raise ValueError('wrong raster size')
    gray = cv.cvtColor(bgr, cv.COLOR_BGR2GRAY)
    b,g,r = bgr.astype(np.int16).transpose(2,0,1)
    mask = ((r>=155)&(r-g>65)&(g-b>20)&(b<115)&(g>30)).astype(np.uint8)
    closed = cv.morphologyEx(mask,cv.MORPH_CLOSE,cv.getStructuringElement(cv.MORPH_CROSS,(3,3)),iterations=2)
    _, _, stats, _ = cv.connectedComponentsWithStats(closed, connectivity=4)
    major = max(stats[1:], key=lambda s:s[-1],default=np.zeros(5))
    _, ids, _, _ = detector.detectBoard(gray)
    return dict(gray_std=float(gray.std()), orange_pixels=int(major[-1]),
                rect=list(map(int,major[:4])),board_corners=0 if ids is None else len(ids))

if __name__=='__main__':
    cv.setNumThreads(1)
    board=cv.aruco.CharucoBoard((9,6),28.,20.,cv.aruco.getPredefinedDictionary(cv.aruco.DICT_4X4_50))
    detector=cv.aruco.CharucoDetector(board)
    f=sys.stdin.buffer
    while True:
        size=f.read(4)
        if not size:break
        n=struct.unpack('>I',size)[0]
        if not 0 < n < 6000000:raise ValueError('unexpected JPEG size')
        print(json.dumps(scan(f.read(n)),allow_nan=False),flush=True)
