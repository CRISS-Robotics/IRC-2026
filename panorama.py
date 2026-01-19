import cv2
import numpy as np
import torch

from lightglue import LightGlue, SuperPoint

device = "cuda" if torch.cuda.is_available() else "cpu"

extractor = SuperPoint(max_num_keypoints=1024).eval().to(device)
matcher = LightGlue(features="superpoint").eval().to(device)

def stitch_images(img1, img2):
    """
    img1: reference (left)
    img2: warped into img1
    """

    def to_tensor(gray):
        return torch.from_numpy(gray / 255.).float()[None, None].to(device)

    gray1 = cv2.cvtColor(img1, cv2.COLOR_BGR2GRAY)
    gray2 = cv2.cvtColor(img2, cv2.COLOR_BGR2GRAY)

    t1 = to_tensor(gray1)
    t2 = to_tensor(gray2)

    with torch.no_grad():
        feats1 = extractor({"image": t1})
        feats2 = extractor({"image": t2})
        matches = matcher({"image0": feats1, "image1": feats2})

    kpts0 = feats1["keypoints"][0].cpu().numpy()
    kpts1 = feats2["keypoints"][0].cpu().numpy()
    matches0 = matches["matches0"][0].cpu().numpy()

    pts1, pts2 = [], []
    for i, j in enumerate(matches0):
        if j > -1:
            pts1.append(kpts0[i])
            pts2.append(kpts1[j])

    if len(pts1) < 20:
        raise RuntimeError("Not enough matches for affine estimation")

    pts1 = np.float32(pts1)
    pts2 = np.float32(pts2)

    H_affine, inliers = cv2.estimateAffinePartial2D(pts2, pts1, method=cv2.RANSAC, ransacReprojThreshold=3.0)

    if H_affine is None:
        raise RuntimeError("Affine estimation failed")
    
    dx = H_affine[0, 2]
    dy = H_affine[1, 2]
    H = np.array([ [1, 0, dx], [0, 1, dy], [0, 0, 1] ], dtype=np.float32)

    h1, w1 = img1.shape[:2]
    h2, w2 = img2.shape[:2]

    corners = np.float32([ [0, 0], [w2, 0], [w2, h2], [0, h2] ]).reshape(-1, 1, 2)

    warped_corners = cv2.perspectiveTransform(corners, H)

    all_corners = np.concatenate((
        warped_corners,
        np.float32([[0, 0], [w1, 0], [w1, h1], [0, h1]]).reshape(-1, 1, 2) ))

    x_min, y_min = np.floor(all_corners.min(axis=0).ravel()).astype(int)
    x_max, y_max = np.ceil(all_corners.max(axis=0).ravel()).astype(int)

    tx, ty = -x_min, -y_min

    T = np.array([ [1, 0, tx], [0, 1, ty], [0, 0, 1] ])

    canvas_w = x_max - x_min
    canvas_h = y_max - y_min
    canvas = np.zeros((canvas_h, canvas_w, 3), dtype=np.float32)

    warped = cv2.warpPerspective(img2, T @ H, (canvas_w, canvas_h) )

    mask_warped = (warped.sum(axis=2) > 0).astype(np.float32)
    mask_ref = np.zeros_like(mask_warped)
    mask_ref[ty:ty+h1, tx:tx+w1] = 1.0

    overlap = mask_warped * mask_ref

    alpha = np.zeros_like(mask_warped)
    x_coords = np.where(overlap.any(axis=0))[0]

    if len(x_coords) > 0:
        x0, x1 = x_coords.min(), x_coords.max()
        alpha[:, x0:x1] = np.linspace(0, 1, x1 - x0)[None, :]
    
    canvas += warped.astype(np.float32)

    for c in range(3):
        canvas[:, :, c] = ( canvas[:, :, c] * (1 - alpha) + warped[:, :, c] * alpha )

    return crop_black_regions(canvas)

def crop_black_regions(image):
    """
    Remove black unused areas
    """
    if image.dtype != np.uint8:
        image = np.clip(image, 0, 255).astype(np.uint8)

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    _, thresh = cv2.threshold(gray, 1, 255, cv2.THRESH_BINARY)

    contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    x, y, w, h = cv2.boundingRect(contours[0])

    return image[y:y+h, x:x+w]

def enforce_ratio(image, min_ratio=3):
    h, w = image.shape[:2]
    if w / h < min_ratio:
        new_w = int(h * min_ratio)
        padded = np.zeros((h, new_w, 3), dtype=np.uint8)
        padded[:, :w] = image
        return padded
    return image

def add_metadata(image, gps_str, elevation_str, accuracy_str, scale="Scale: 1 m", direction="N ↑"):
    overlay = image.copy()

    font = cv2.FONT_HERSHEY_SIMPLEX
    color = (100, 100, 100)
    thickness = 2

    y = 40
    for text in [
        f"GPS: {gps_str}",
        f"Elevation: {elevation_str}",
        f"Accuracy: {accuracy_str}",
        scale,
        direction
    ]:
        cv2.putText(overlay, text, (20, y), font, 0.8, color, thickness)
        y += 35

    return overlay

if __name__ == "__main__":
    img_left = cv2.imread("/home/navya-1927/img_join/left.jpeg")
    img_right = cv2.imread("/home/navya-1927/img_join/right.jpeg")

    panorama = stitch_images(img_left, img_right)
    panorama = enforce_ratio(panorama)

    # --- Demo values (only for standalone testing) ---
    gps_str = "28.6139 N, 77.2090 E"
    elevation_str = "216 m"
    accuracy_str = "±2.5 m"

    panorama = add_metadata(panorama, gps_str=gps_str, elevation_str=elevation_str, accuracy_str=accuracy_str, scale="Scale bar: 1 m", direction="N")
    cv2.imwrite("final_panorama.jpg", panorama)
    max_width = 1200  # or whatever fits your screen
    h, w = panorama.shape[:2]

    if w > max_width:
        scale = max_width / w
        panorama_display = cv2.resize(panorama, (int(w * scale), int(h * scale)))
    else:
        panorama_display = panorama

    cv2.imshow("Panorama", panorama_display)
    cv2.waitKey(0)
    cv2.destroyAllWindows()