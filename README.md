# Visão RGB-D e Odometria Visual 3D (IC - SLAM)

Repositório dedicado ao desenvolvimento e validação do pipeline de visão computacional RGB-D, reconstrução de nuvens de pontos 3D, odometria visual e avaliação de acúmulo de erro (*drift*) como base para o projeto de Iniciação Científica sobre geração de *ground truth* e avaliação de sensores RGB-D/IMU.

Nesta etapa inicial, o pipeline é validado utilizando o dataset público **TUM RGB-D (`freiburg1_desk`)** como ambiente controlado antes da integração direta com os sensores físicos (**Intel RealSense D456**, **Luxonis OAK-D Pro**) e dados inerciais (IMU).

---

## Estrutura do Repositório

* **`funcoes.py`**: Módulo auxiliar responsável pela sincronização temporal entre os arquivos `rgb.txt` e `depth.txt` por proximidade de *timestamps*.
* **`visualizador_filme.py`**: Script de visualização em tempo real que gera e renderiza continuamente a nuvem de pontos 3D de cada frame utilizando o ciclo de renderização (`Visualizer`) do Open3D.
* **`odometria_icp.py`**: Pipeline de odometria visual 3D que realiza:
  * Pré-processamento com *Voxel Downsampling* ($0.02\text{ m}$) e estimação de normais;
  * Alinhamento quadro a quadro via **ICP (*Iterative Closest Point*) / Colored ICP**;
  * Acumulação da matriz de transformação global ($T_{\text{global}} \in SE(3)$) e reconstrução do mapa 3D;
  * Leitura, sincronização e alinhamento do arquivo `groundtruth.txt` (conversão de quatérnios e ajuste de referencial);
  * Cálculo do **Erro Absoluto de Trajetória (ATE)** e renderização comparativa em 3D.

---

## Pré-requisitos e Instalação

O projeto foi desenvolvido e testado em **Python 3.11**. Para instalar as dependências, recomenda-se o uso de um ambiente virtual (`venv`):

```bash
python -m venv venv
# No Windows:
venv\Scripts\activate
# No Linux/macOS:
source venv/bin/activate

pip install opencv-python open3d numpy
```

---

## Configuração do Dataset (TUM RGB-D)

Por questões de tamanho, as imagens do dataset não são versionadas neste repositório (estão listadas no `.gitignore`). Para reproduzir os testes:

1. Acesse a página oficial do benchmark [TUM RGB-D Dataset](https://cvg.cit.tum.de/data/datasets/rgbd-dataset/download) e faça o download da sequência **`freiburg1_desk`** (`rgbd_dataset_freiburg1_desk.tgz`).
2. Extraia o conteúdo na raiz deste repositório, mantendo a estrutura:

```text
visao-rgbd-lab/
├── rgbd_dataset_freiburg1_desk/
│   ├── rgb/
│   ├── depth/
│   ├── rgb.txt
│   ├── depth.txt
│   └── groundtruth.txt
├── funcoes.py
├── visualizador_filme.py
├── odometria_icp.py
├── .gitignore
└── README.md
```

---

## Como Executar

* **Visualização da sequência RGB-D em 3D (tempo real):**
  ```bash
  python visualizador_filme.py
  ```

* **Odometria Visual 3D, reconstrução do mapa e cálculo de ATE:**
  ```bash
  python odometria_icp.py
  ```
  Ao final do processamento, o terminal exibe o erro médio e máximo (ATE) e abre a janela interativa do Open3D contendo:
  * **Nuvem de pontos**: mapa 3D acumulado;
  * **Linha vermelha**: trajetória estimada pela odometria visual;
  * **Linha verde**: trajetória de referência (*ground truth* do dataset TUM);
  * **Eixos RGB**: orientação estimada da câmera ao longo do percurso.

---

## Resultados Preliminares (Avaliação de Drift - ATE)

Testes iniciais realizados na sequência `rgbd_dataset_freiburg1_desk` (resolução $640 \times 480$, $f_x = 517.3$, $f_y = 516.5$, $c_x = 318.6$, $c_y = 255.3$, `depth_scale = 5000.0`), comparando a trajetória estimada com o *ground truth* alinhado no frame inicial:

| Método de Registro | Configuração de Teste | ATE Médio (m) | ATE Máximo (m) |
| :--- | :--- | :---: | :---: |
| **ICP *Point-to-Plane*** | 200 frames (`[:400:2]`), `depth_trunc=5.0`, `init=I` | 0.4964 | 0.9114 |
| **ICP *Point-to-Plane*** | 400 frames (`[:400]`), `depth_trunc=3.0`, velocidade constante | 0.5353 | 0.9422 |
| **Colored ICP** | 400 frames (`[:400]`), `depth_trunc=3.0`, `voxel=0.02` | **0.2745** | **0.3859** |

**Observações:**
* O ICP puramente geométrico apresenta maior escorregamento (*drift*) em regiões dominadas por superfícies planas (como tampos de mesa e paredes) e sofre com a propagação de erros incrementais em sequências mais longas.
* A inclusão da informação fotométrica (cor/textura) no **Colored ICP** reduziu o erro médio em quase 50%, travando o alinhamento em detalhes visuais da cena.

---

## Próximos Passos

* [ ] Implementação de Odometria RGB-D Híbrida (`compute_rgbd_odometry`) e otimização global (*Pose Graph* / *Loop Closure*).
* [ ] Estudo e testes com os drivers Python das câmeras **RealSense D456** (`pyrealsense2`) e **OAK-D Pro** (`depthai`).
* [ ] Calibração estática (*bias* e variância) de IMU e fusão visual-inercial (EKF).
* [ ] Validação experimental comparando os sensores com o *ground truth* obtido via braço robótico.
