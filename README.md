# Kinect Teste (Xbox 360)

Teste de camera, profundidade e mapeamento do corpo do Kinect no Xbox 360.

## O que foi corrigido (alinhamento das linhas com a pessoa)

As linhas do esqueleto nao batiam na pessoa porque o programa ignorava a
calibracao que o driver da camera fornece:

1. **Codigo 24 (tabela raw -> mm).** O programa antes usava uma formula
   aproximada (`tanf`) para virar distancia. Agora pede a tabela real ao
   sensor e so cai na formula aproximada se o comando falhar. Com a distancia
   correta, o recorte do corpo (600..3500 mm) para de pegar o fundo ou
   perder a pessoa.
2. **Codigo 14 (registro profundidade -> camera de cor).** IR e RGB sao
   cameras separadas no Kinect, com distancia entre si (parallax) e
   calibragem propria. Agora os 29 parametros de retificacao e os dados do
   "zero plane" sao lidos e usados para converter cada ponto do esqueleto
   da profundidade para a coordenada correspondente na camera de cor
   (matematica do libfreenect, `register.c`).
3. **Linhas verdes por cima da camera de cor.** Alem do painel de
   profundidade (direita), o esqueleto agora e desenhado sobre a imagem de
   cor (esquerda) ja na coordenada espelhada que a tela usa, entao acompanha
   a pessoa em movimento. O painel da direita continua igual, como
   referencia.

Se o codigo 14 falhar (`reg sem` na mensagem da tela), o overlay da camera
de cor fica desligado e o programa cai no comportamento anterior, sem
travar.

## Pastas e arquivos

- `main.c`: tela, pedidos ao driver (codigos 0, 27, 13, **24**, **14**, 25,
  5), desenho dos dois paineis e overlay registrado na cor.
- `track.c` / `track.h`: estimativa simples de corpo na profundidade (C puro).
- `register.c` / `register.h`: registro IR -> RGB (C puro, testavel no PC).
- `xdk/main.cpp`: rascunho com a API oficial NUI do XDK (NAO compilado pelo
  GitHub; abrir num projeto Xbox 360 no VS 2010).
- `test/`: testes no PC com gcc (nao fazem parte do build do XDK).
- `referencia/pr1274.diff`: diff do PR #1274 do Xenia que definiu o layout
  dos blocos dos comandos, usado como referencia.

## Compilar (xsdk, .xex)

1. Envie os arquivos para o GitHub (git push).
2. Abra a aba Actions, espere "Compilar para Xbox 360" terminar.
3. Baixe o artefato `kinect_teste_xex`.

## Testar no PC (so logica, sem camera)

```sh
sh test/run_tests.sh
```

Roda `test/test_register.c` (tabelas de registro) e `test/test_track.c`
(silhueta sintetica) e faz uma checagem de sintaxe do `main.c` com stubs em
`test/stubs/`. Nenhum depende do XDK.

## Rodar no console

Console RGH/JTAG, TV em 720p, Kinect conectado e funcionando no dashboard.
Abra o .xex, aperte A, fique a uns 2 metros, corpo inteiro na tela.
BACK sai.

Na linha 1 da tela: `estado`, versao, `c24` (tabela de profundidade),
`c14` (registro), `reg ok/sem` e `c25`. Se `c24` ou `c14` vierem
diferentes de 0, mande o `kinect_teste.log` da pasta do .xex.

## Observacoes

- Espelhamento: os dois paineis sao desenhados espelhados (estilo selfie);
  a conversao de registro e feita nas coordenadas cruas da camera antes
  de espelhar, para nao inverter a linha.
- `dcmos_rcmos_distance` menor/zero usa 2.4 cm, como faz o libfreenect.
- `start_lines` do padding de registro nao e exposto pelo driver do PR
  #1274; tratado como 0.
