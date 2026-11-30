"""Detect small, rotated QR targets while returning original-image pixels."""
import cv2

def detect_corners(detector,image):
    import numpy as np
    height,width=image.shape[:2]
    for scale in (1.,1.5,2.,3.):
        frame=image if scale==1 else cv2.resize(image,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC)
        found,points=detector.detect(frame)
        if not found or points is None:
            continue
        points=points if scale==1 else (points+.5)/scale-.5
        quad=points.reshape(4,2)
        edges=np.linalg.norm(np.roll(quad,-1,axis=0)-quad,axis=1)
        # Reject detector extrapolations outside the image and degenerate quads.
        if np.any(quad<8) or np.any(quad>np.array([width,height])-9):
            continue
        if edges.min()<8 or edges.max()/edges.min()>2:
            continue
        if not cv2.isContourConvex(quad.astype(np.float32)):
            continue
        return True,points
    return False,None


def decode_payload(detector,image):
    payload,_,_=detector.detectAndDecode(image)
    if payload:
        return payload
    for scale in (1.5,2.,3.):
        enlarged=cv2.resize(image,None,fx=scale,fy=scale,interpolation=cv2.INTER_CUBIC)
        payload,_,_=detector.detectAndDecode(enlarged)
        if payload:
            return payload
    return ''
