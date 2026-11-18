import cv2 
import os

def encontrar_par_mais_proximo(linhas_rgb,linhas_depth):
    dicionario=dict()
    for linha_r in linhas_rgb:
        if not linha_r.startswith("#"):
            partes_r = linha_r.split()
            timestamp_r =float(partes_r[0]) 
            caminho_r=partes_r[1]
            caminho_referencia=None
            referencia=float('inf')
            for linha_d in linhas_depth:
                if not linha_d.startswith('#'):
                    partes_d=linha_d.split()
                    timestamp_d=float(partes_d[0])
                    caminho_d=partes_d[1]
                    diferença=abs(timestamp_r-timestamp_d)
                    if diferença<referencia:
                        referencia=diferença
                        caminho_referencia=caminho_d
            dicionario[caminho_r]=caminho_referencia

    return dicionario

