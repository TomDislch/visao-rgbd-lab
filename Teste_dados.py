import cv2 
import os
import open3d as o3d
from funcoes import encontrar_par_mais_proximo

#Pega os caminhos reais
pasta_dataset=r"rgbd_dataset_freiburg1_desk"
caminho_rgb_txt = os.path.join(pasta_dataset, "rgb.txt")
caminho_depth_txt = os.path.join(pasta_dataset, "depth.txt")

#separa a lista em linhas
with open(caminho_rgb_txt, "r") as arquivo:
    linhas_rgb = arquivo.readlines()

with open(caminho_depth_txt, "r") as arquivo:
    linhas_depth = arquivo.readlines()

#faz a correspondência entre cada linha
dicionario=encontrar_par_mais_proximo(linhas_rgb,linhas_depth)

intrinsics = o3d.camera.PinholeCameraIntrinsic(640, 480, 517.3, 516.5, 318.6, 255.3)

vis =o3d.visualization.Visualizer()
vis.create_window(window_name="Filme 3D", width=800, height=600)
pcd=o3d.geometry.PointCloud()


primeiro_frame=True
for caminho_r,caminho_d in dicionario.items():
    caminho_rgb_real= os.path.join(pasta_dataset, caminho_r)
    caminho_depth_real= os.path.join(pasta_dataset, caminho_d)

    imagem_rgb = cv2.imread(caminho_rgb_real)
    imagem_depth=cv2.imread(caminho_depth_real, cv2.IMREAD_UNCHANGED)
    
    Imagem_rgb_convertida=cv2.cvtColor(imagem_rgb,cv2.COLOR_BGR2RGB)
    
    o3d_rgb= o3d.geometry.Image(Imagem_rgb_convertida)
    o3d_depth= o3d.geometry.Image(imagem_depth)
    rgbd_image= o3d.geometry.RGBDImage.create_from_color_and_depth(o3d_rgb,o3d_depth,depth_scale=5000.0,convert_rgb_to_intensity=False,depth_trunc=5.0)
    pcd_temp = o3d.geometry.PointCloud.create_from_rgbd_image(rgbd_image, intrinsics)
    pcd_temp.transform([[1, 0, 0, 0],
               [0, -1, 0, 0],
               [0, 0, -1, 0],
               [0, 0, 0, 1]])
    pcd.points=pcd_temp.points
    pcd.colors=pcd_temp.colors

    if primeiro_frame:
        vis.add_geometry(pcd)
        primeiro_frame=False
    else:
        vis.update_geometry(pcd)
    vis.update_renderer()
    if not vis.poll_events():
        break


    #cv2.imshow("Filminho dos dados", imagem_depth)
    #cv2.imshow("Filminho das imagens", imagem_rgb)
    # teste no terminal para ver se tá tudo certinho
    #print(f"Tipo de dado: {imagem_depth.dtype}")
    #print(f"Distância mínima (raw): {imagem_depth.min()} | Máxima (raw): {imagem_depth.max()}")
    #cv2.waitKey(33)



#cv2.waitKey(0)
cv2.destroyAllWindows()
vis.destroy_window()

    
  
