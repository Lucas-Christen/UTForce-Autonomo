import numpy as np

from formula_autonomy.perception.cone_color import CameraModel, ConeColorClassifier, bgr_to_hsv, classify_roi, fuse_side


def paint(img, cam, x, y, color_bgr):
    proj = cam.project(x, y, -0.98 + 0.15)
    assert proj is not None
    u, v, d = proj
    h = int(cam.fx * 0.15 / d)
    img[int(v - h):int(v + h), int(u - h * 0.6):int(u + h * 0.6)] = color_bgr


def test_focal_length_from_hfov():
    cam = CameraModel()
    assert abs(cam.fx - 381.3) < 1.0
    u, v, d = cam.project(10.0, 0.0, -0.98 + 0.15)
    assert abs(u - 320) < 1e-6 and v > 180       # cone abaixo do horizonte da camera


def test_bgr_to_hsv_matches_opencv_convention():
    hsv = bgr_to_hsv(np.array([[[255, 0, 0]], [[0, 255, 255]], [[0, 128, 255]]], dtype=np.uint8))
    assert abs(hsv[0, 0, 0] - 120) < 1.0      # azul puro: H=120
    assert abs(hsv[1, 0, 0] - 30) < 1.0       # amarelo: H=30
    assert 8 <= hsv[2, 0, 0] <= 18            # laranja


def test_classifier_reads_cone_colors():
    cam = CameraModel()
    img = np.full((360, 640, 3), (60, 60, 60), dtype=np.uint8)        # asfalto cinza
    paint(img, cam, 6.0, 1.8, (235, 90, 15))     # azul a esquerda
    paint(img, cam, 6.0, -1.8, (15, 215, 240))   # amarelo a direita
    paint(img, cam, 4.0, 0.0, (0, 100, 255))     # laranja
    clf = ConeColorClassifier(cam)
    res = clf.classify(img, [(6.0, 1.8), (6.0, -1.8), (4.0, 0.0), (5.0, 8.0)])
    assert [r['color'] for r in res[:3]] == ['blue', 'yellow', 'orange']
    assert all(r['confidence'] > 0.5 for r in res[:3])
    assert res[3]['color'] is None and res[3]['uv'] is None           # fora do campo de visao (u < 0)


def test_fuse_side_prefers_reliable_color():
    assert fuse_side('blue', 'right') == 'left'
    assert fuse_side('yellow', 'left') == 'right'
    assert fuse_side(None, 'left') == 'left' and fuse_side('orange', 'right') == 'right'
    assert classify_roi(np.zeros((0, 0, 3))) == (None, 0.0)


def test_blob_detection_estimates_ground_position_beyond_lidar_range():
    from formula_autonomy.perception.cone_color import detect_cone_blobs
    cam = CameraModel()
    img = np.full((360, 640, 3), (60, 60, 60), dtype=np.uint8)
    for x, y, bgr in ((12.0, 1.6, (235, 90, 15)), (9.0, -1.6, (15, 215, 240))):
        u, v_base, _ = cam.project(x, y, -0.98)                  # base do cone no solo
        _, v_top, _ = cam.project(x, y, -0.98 + 0.30)
        top, bottom = int(round(v_top)), int(round(v_base))       # linhas [top, bottom): base toca o solo em v_base
        for r in range(top, bottom):                              # triangulo: largura cresce para baixo
            half = max(1, int((r - top + 1) * 0.4))
            img[r, int(u) - half:int(u) + half + 1] = bgr
    blobs = sorted(detect_cone_blobs(img, cam), key=lambda b: b['x'])
    assert [b['color'] for b in blobs] == ['yellow', 'blue']
    # 1 px na base ~ 10 % da distancia a 9-12 m (camera a 0.26 m do solo): tolerancia de 15 %
    assert abs(blobs[0]['x'] - 9.0) < 0.15 * 9.0 and abs(blobs[0]['y'] + 1.6) < 0.3
    assert abs(blobs[1]['x'] - 12.0) < 0.15 * 12.0 and abs(blobs[1]['y'] - 1.6) < 0.4
