"""Avalia a cor dos cones pela camera contra a cor real do mundo, a partir de um bag (camera+lidar+odom).

Mede: (1) acerto do classificador nas deteccoes do LiDAR que caem dentro da imagem, por distancia;
(2) com --blobs, o erro de posicao das manchas coloridas vistas so pela camera; (3) a cor final de cada cone
do mapa global apos a votacao (o que o planejador FSD recebe).

Gravar:  ros2 bag record -s mcap -o <bag_dir> /camera/image_raw /lidar/points /odom /clock
Uso:     python3 tools/eval_cone_color.py <bag_dir> <mundo|arquivo.sdf> <pasta_saida> [--blobs] [--reproject]
(com ROS e o workspace "sourced"; salva ate 6 imagens de acerto/erro/sem cor com a caixa projetada)
"""
import math
import os
import sys
from collections import Counter, defaultdict

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
import sensor_msgs_py.point_cloud2 as pc2
from PIL import Image, ImageDraw

from formula_autonomy.perception.cone_detector import ConeDetector
from formula_autonomy.perception.cone_color import ConeColorClassifier, detect_cone_blobs, bgr_to_hsv
from formula_autonomy.perception.world_cone_colors import WorldConeColors
from formula_autonomy.perception.cone_map import GlobalConeMap
from formula_autonomy.geometry import local_to_global, global_to_local, yaw_from_quaternion


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    imgs, scans, odoms = [], [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic not in ('/camera/image_raw', '/lidar/points', '/odom'):
            continue
        msg = deserialize_message(data, get_message(types[topic]))
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if topic == '/camera/image_raw':
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step // 3, 3)[:, :msg.width, :]
            if msg.encoding == 'rgb8':
                arr = arr[:, :, ::-1]
            imgs.append((st, arr.copy()))
        elif topic == '/lidar/points':
            scans.append((st, pc2.read_points_numpy(msg, field_names=['x', 'y', 'z'], skip_nans=True)))
        else:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            odoms.append((st, p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)))
    return imgs, scans, odoms


REPROJECT = '--reproject' in sys.argv
BLOBS = '--blobs' in sys.argv
blob_err = defaultdict(list); blob_col = Counter()


def main():
    bag, world, out = sys.argv[1], sys.argv[2], sys.argv[3]
    os.makedirs(out, exist_ok=True)
    imgs, scans, odoms = read_bag(bag)
    print(f'imagens {len(imgs)} scans {len(scans)} odom {len(odoms)}')
    img_t = np.array([s for s, _ in imgs]); od_t = np.array([o[0] for o in odoms])
    gt = WorldConeColors.from_world(world, match_radius=0.8)
    det, clf = ConeDetector(), ConeColorClassifier()
    off = det.p.sensor_x_offset
    conf = Counter(); by_dist = defaultdict(Counter); dt_img = []
    saved = Counter(); out_of_frame = Counter(); cmap = GlobalConeMap()
    for st, pts in scans:
        d = det.detect(pts)
        if d.status != 'ok':
            continue
        oi = int(np.argmin(np.abs(od_t - st))); _, x, y, yaw = odoms[oi]
        ii = int(np.argmin(np.abs(img_t - st))); dt_img.append(img_t[ii] - st)
        img = imgs[ii][1]
        cones = d.left + d.right
        res = clf.classify(img, [(cx + off, cy) for cx, cy in cones])
        for (cx, cy), r in zip(cones, res):
            gx, gy = local_to_global(x, y, yaw, cx, cy)
            truth = gt.color_at(gx, gy) or 'sem_gt'
            pred = r['color'] or 'none'
            cmap.add(gx, gy, 'left', r['color'])
            if r['uv'] is None:
                out_of_frame[min(int(math.hypot(cx, cy) // 2) * 2, 10)] += 1
                continue
            conf[(truth, pred)] += 1
            dist = math.hypot(cx, cy)
            by_dist[min(int(dist // 2) * 2, 10)][(truth == pred)] += 1
            key = 'ok' if truth == pred else ('none' if pred == 'none' else 'errado')
            if r['uv'] is not None and saved[key] < 6 and dist > 2.5:
                saved[key] += 1
                im = Image.fromarray(img[:, :, ::-1].copy()); dr = ImageDraw.Draw(im)
                u, v = r['uv']; dr.rectangle([u - 12, v - 18, u + 12, v + 18], outline=(255, 0, 255), width=2)
                dr.text((5, 5), f'real={truth} pred={pred} conf={r["confidence"]:.2f} d={dist:.1f}m dt_img={1000*(img_t[ii]-st):.0f}ms', fill=(255, 0, 255))
                im.save(os.path.join(out, f'{key}_{saved[key]}.png'))
        if BLOBS:
            for b in detect_cone_blobs(img, clf.cam):
                bx, by = local_to_global(x, y, yaw, b['x'] - off, b['y'])
                cmap.add_color_observation(bx, by, b['color'])
                # erro de posicao: cone real mais proximo
                dmin = min((math.hypot(c[0] - bx, c[1] - by), c[2]) for c in gt.cones)
                rng = math.hypot(b['x'] - off, b['y'])
                blob_err[min(int(rng // 4) * 4, 16)].append(dmin[0]); blob_col[(dmin[1] == b['color'])] += 1
        if REPROJECT:
            # cones ja mapeados (nao detectados agora) projetados na imagem: votam pelo indice do mapa
            idx, pts = [], []
            for i, (mx, my, _) in enumerate(cmap.cones):
                lx, ly = global_to_local(x, y, yaw, mx, my)
                if 1.6 < lx < 25.0 and all(math.hypot(lx - cx, ly - cy) > 0.5 for cx, cy in cones):
                    idx.append(i); pts.append((lx + off, ly))
            for i, r in zip(idx, clf.classify(img, pts)):
                if r['color']:
                    cmap._vote(i, r['color'], 1.0)
    total = sum(conf.values())
    print(f'deteccoes avaliadas: {total} | atraso imagem-scan: mediana {1000*np.median(np.abs(dt_img)):.0f} ms, max {1000*np.max(np.abs(dt_img)):.0f} ms')
    truths = sorted({t for t, _ in conf}); preds = sorted({p for _, p in conf})
    print('real \\ previsto: ' + ' '.join(f'{p:>7s}' for p in preds))
    for t in truths:
        print(f'{t:>15s}: ' + ' '.join(f'{conf[(t, p)]:7d}' for p in preds))
    acc = sum(v for (t, p), v in conf.items() if t == p) / max(1, total)
    print(f'acerto total: {100*acc:.1f}%')
    for b in sorted(set(by_dist) | set(out_of_frame)):
        c = by_dist[b]; print(f'  {b}-{b+2} m: acerto {100*c[True]/max(1,c[True]+c[False]):.0f}% ({c[True]+c[False]} na imagem, {out_of_frame[b]} fora da imagem)')
    # mapa com votos: cor final de cada cone mapeado vs real
    mc = Counter()
    for i, (mx, my, _) in enumerate(cmap.cones):
        truth = gt.color_at(mx, my) or 'sem_gt'
        mc[(truth, cmap.color_of_index(i) or 'none')] += 1
    for b in sorted(blob_err):
        e = np.array(blob_err[b]); print(f'  manchas {b}-{b+4} m: n={len(e)} erro pos mediana {np.median(e):.2f} m p90 {np.percentile(e,90):.2f} m')
    if blob_col: print(f'  cor da mancha = cor do cone real mais proximo: {100*blob_col[True]/sum(blob_col.values()):.1f}%')
    print(f'MAPA (votos): {len(cmap.cones)} cones')
    for t in sorted({t for t, _ in mc}):
        print(f'{t:>15s}: ' + ' '.join(f'{p}={mc[(t, p)]}' for p in sorted({p for _, p in mc})))
    ok = sum(v for (t, p), v in mc.items() if t == p); wrong = sum(v for (t, p), v in mc.items() if p != 'none' and t != p)
    nv = Counter()
    for i, (mx, my, _) in enumerate(cmap.cones):
        if cmap.color_of_index(i) is None:
            nv[int(sum(cmap.votes[i].values()))] += 1
    print('sem cor por n de votos:', dict(sorted(nv.items())))
    for mv in (1.0, 2.0):
        cmap.color_min_votes = mv
        r = Counter('ok' if cmap.color_of_index(i) == (gt.color_at(mx, my)) else ('none' if cmap.color_of_index(i) is None else 'err') for i, (mx, my, _) in enumerate(cmap.cones))
        print(f'  min_votes={mv}: {dict(r)}')
    cmap.color_min_votes = 2.0
    print(f'mapa: certos {ok}, errados {wrong}, sem cor {sum(v for (t,p),v in mc.items() if p=="none")}')


if __name__ == '__main__':
    main()

