// Registro profundidade -> camera de cor do Kinect v1.
// Porta pura-C da matematica do libfreenect (registration.c, Apache-2.0):
//  - tabela de retificacao registration_table (29 parametros da camera);
//  - tabela deslocamento horizontal depth_to_rgb_shift (parallax entre a
//    camera infravermelha e a camera RGB, que depende da distancia).
// Nao depende de XDK: compila no Xbox e no PC (testes em test/).
#ifndef REGISTER_H
#define REGISTER_H

#include <stdint.h>

#define REG_W 640
#define REG_H 480
#define REG_SHIFT_MAX_MM 10000
#define REG_INFO_WORDS 29

// 29 palavras lidas no pedido de registro (codigo 14), a partir do byte +8.
// A ordem eh a da estrutura freenect_reg_info do libfreenect; palavras que
// o algoritmo nao usa ficam no lugar certo para nao deslocar as demais.
typedef struct {
	int32_t w[REG_INFO_WORDS];
} RegInfo;

// Dados do "zero plane" (codigo 14, fim do bloco).
typedef struct {
	double dcmos_rcmos_distance; // distancia entre as cameras IR e RGB, em cm
	double reference_distance;    // distancia de referencia, em mm
	double reference_pixel_size; // tamanho do pixel no plano de referencia
} RegZeroPlane;

typedef struct {
	int32_t (*table)[2];          // [REG_W*REG_H]: x fixo em 1/256, y em pixels
	int32_t *shift;               // [REG_SHIFT_MAX_MM]: deslocamento x fixo em 1/256
	int ready;
} Registration;

// Monta as tabelas. Retorna 0 em sucesso; em erro ready fica 0 e o chamador
// deve apenas nao desenhar o mapeamento sobre a camera de cor.
int reg_build(Registration *reg, const RegInfo *info, const RegZeroPlane *zp);

// Converte um pixel de profundidade (coordenadas cruas da camera IR, sem
// espelho) para a coordenada correspondente na camera de cor (crua, sem
// espelho). mm eh a distancia em milimetros daquele pixel.
void reg_depth_to_rgb(const Registration *reg, int dx, int dy, uint16_t mm,
                      int *rgb_x, int *rgb_y);

#endif
