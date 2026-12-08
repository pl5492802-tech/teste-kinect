# Kinect Teste (Xbox 360)

Teste de camera, profundidade e mapeamento do corpo do Kinect no Xbox 360.

## Pastas
- `main.c`, `track.c`, `track.h`, `CMakeLists.txt`: versao xsdk (compila no GitHub Actions).
  Esta versao mostra na tela o bloco devolvido pelo comando 0 e nao desiste se o estado vier 0.
- `xdk/main.cpp`: rascunho com a API oficial NUI do XDK. NAO e compilado pelo GitHub
  (o XDK e proprietario): abra num projeto Xbox 360 no VS 2010.

## Compilar (xsdk)
1. Envie os arquivos para o GitHub (git push).
2. Abra a aba Actions, espere "Compilar para Xbox 360" terminar (a primeira vez demora).
3. Baixe o artefato `kinect_teste_xex`.

## Rodar
Console RGH/JTAG, TV em 720p, Kinect conectado e funcionando no dashboard.
Abra o .xex, aperte A, fique a uns 2 metros. BACK sai.
Se travar: desligue pelo botao e envie o `kinect_teste.log` da pasta do .xex.
