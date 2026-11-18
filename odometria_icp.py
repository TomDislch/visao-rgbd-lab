import cv2
import os
import open3d as o3d
import numpy as np
import copy
from funcoes import encontrar_par_mais_proximo

# Pega os caminhos reais
pasta_dataset = r"rgbd_dataset_freiburg1_desk"
caminho_rgb_txt = os.path.join(pasta_dataset, "rgb.txt")
caminho_depth_txt = os.path.join(pasta_dataset, "depth.txt")
caminho_gt_txt = os.path.join(pasta_dataset, "groundtruth.txt")

# Separa a lista em linhas
with open(caminho_rgb_txt, "r") as arquivo:
    linhas_rgb = arquivo.readlines()

with open(caminho_depth_txt, "r") as arquivo:
    linhas_depth = arquivo.readlines()

# Carrega o groundtruth (formato TUM: timestamp tx ty tz qx qy qz qw)
timestamps_gt = []
dados_gt = []
with open(caminho_gt_txt, "r") as arquivo:
    for linha in arquivo:
        if not linha.startswith("#") and linha.strip():
            partes = [float(x) for x in linha.split()]
            timestamps_gt.append(partes[0])
            dados_gt.append(partes[1:])
timestamps_gt = np.array(timestamps_gt)

# Faz a correspondência entre cada linha
dicionario = encontrar_par_mais_proximo(linhas_rgb, linhas_depth)

intrinsics = o3d.camera.PinholeCameraIntrinsic(640, 480, 517.3, 516.5, 318.6, 255.3)

T_flip = np.array([
    [1,  0,  0, 0],
    [0, -1,  0, 0],
    [0,  0, -1, 0],
    [0,  0,  0, 1]
])

T_global = np.eye(4)
T_gt_0 = None
mapa_global = o3d.geometry.PointCloud()

pcd_anterior = None

eixos_camera = []
trajetoria = []
trajetoria_gt = []
ultima_transformacao=np.eye(4)
for i, (caminho_r, caminho_d) in enumerate(list(dicionario.items())[:400]):
    caminho_rgb_real = os.path.join(pasta_dataset, caminho_r)
    caminho_depth_real = os.path.join(pasta_dataset, caminho_d)

    imagem_rgb = cv2.imread(caminho_rgb_real)
    imagem_depth = cv2.imread(caminho_depth_real, cv2.IMREAD_UNCHANGED)
    
    Imagem_rgb_convertida = cv2.cvtColor(imagem_rgb, cv2.COLOR_BGR2RGB)
    
    o3d_rgb = o3d.geometry.Image(Imagem_rgb_convertida)
    o3d_depth = o3d.geometry.Image(imagem_depth)
    rgbd_image = o3d.geometry.RGBDImage.create_from_color_and_depth(
        o3d_rgb, o3d_depth, depth_scale=5000.0, convert_rgb_to_intensity=False, depth_trunc=3.0
    )
    pcd_atual = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd_image, intrinsics)
    pcd_atual.transform(T_flip)
    pcd_atual = pcd_atual.voxel_down_sample(voxel_size=0.02)
    pcd_atual.estimate_normals(
        search_param=o3d.geometry.KDTreeSearchParamHybrid(radius=0.05, max_nn=30)
    )

    if pcd_anterior is None:
        mapa_global += pcd_atual
        pcd_anterior = pcd_atual
        trajetoria.append(T_global[:3, 3].copy())
    else:
        resultado = o3d.pipelines.registration.registration_colored_icp(
            source=pcd_atual,
            target=pcd_anterior,
            max_correspondence_distance=0.05,
            init=ultima_transformacao,
            estimation_method=o3d.pipelines.registration.TransformationEstimationForColoredICP()
        )
        ultima_transformacao = resultado.transformation
        T_global = T_global @ resultado.transformation
        trajetoria.append(T_global[:3, 3].copy())
        pcd_alinhado = copy.deepcopy(pcd_atual)
        pcd_alinhado.transform(T_global)
        mapa_global += pcd_alinhado
        pcd_anterior = pcd_atual

    # Sincroniza e alinha o groundtruth deste frame
    ts_rgb = float(os.path.splitext(os.path.basename(caminho_r))[0])
    idx_gt = np.argmin(np.abs(timestamps_gt - ts_rgb))
    tx, ty, tz, qx, qy, qz, qw = dados_gt[idx_gt]

    T_gt = np.eye(4)
    T_gt[:3, :3] = o3d.geometry.get_rotation_matrix_from_quaternion([qw, qx, qy, qz])
    T_gt[:3, 3] = [tx, ty, tz]

    if T_gt_0 is None:
        T_gt_0 = T_gt

    T_gt_rel = np.linalg.inv(T_gt_0) @ T_gt
    T_gt_alinhado = T_flip @ T_gt_rel @ T_flip
    trajetoria_gt.append(T_gt_alinhado[:3, 3].copy())

    # A cada 15 frames, cria um eixo na posição e rotação atual da câmera
    if i % 15 == 0:
        eixo = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.1)
        eixo.transform(T_global)
        eixos_camera.append(eixo)

# Métrica rápida de erro acumulado (ATE) no terminal
erros = np.linalg.norm(np.array(trajetoria) - np.array(trajetoria_gt), axis=1)
print(f"Erro médio (ATE): {np.mean(erros):.4f} m | Erro máximo: {np.max(erros):.4f} m")

# Linha vermelha: trajetória estimada pelo ICP
linhas = [[i, i + 1] for i in range(len(trajetoria) - 1)]
caminho_3d = o3d.geometry.LineSet()
caminho_3d.points = o3d.utility.Vector3dVector(trajetoria)
caminho_3d.lines = o3d.utility.Vector2iVector(linhas)
caminho_3d.paint_uniform_color([1, 0, 0])

# Linha verde: trajetória real (groundtruth)
linhas_gt = [[i, i + 1] for i in range(len(trajetoria_gt) - 1)]
caminho_gt = o3d.geometry.LineSet()
caminho_gt.points = o3d.utility.Vector3dVector(trajetoria_gt)
caminho_gt.lines = o3d.utility.Vector2iVector(linhas_gt)
caminho_gt.paint_uniform_color([0, 1, 0])

o3d.visualization.draw_geometries([mapa_global, caminho_3d, caminho_gt] + eixos_camera)