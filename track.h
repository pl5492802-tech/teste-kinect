// Mapeamento do corpo a partir da profundidade. C puro, testavel no PC.
#ifndef TRACK_H
#define TRACK_H
#include <stdbool.h>
#include <stdint.h>

enum { TW = 160, TH = 120 };
typedef struct { int x, y; } Point;
typedef struct {
	bool found;
	int pixels;
	Point head, neck, hip, left_hand, right_hand, left_foot, right_foot;
	bool left_up, right_up, left_open, right_open;
} Body;

// mm[]: distancia em milimetros (0 = sem dado), imagem ja espelhada.
// mask[]: sai com 1 onde esta a pessoa.
void track_body(const uint16_t mm[TW * TH], uint8_t mask[TW * TH], Body *body);
#endif
