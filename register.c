// Registro profundidade -> camera de cor, porta pura-C do libfreenect
// (src/registration.c, Apache-2.0). Ver register.h.
#include "register.h"

#include <string.h>

// Constantes do libfreenect (registration.c).
#define S2D_PIXEL_CONST 10.0
#define S2D_CONST_OFFSET 0.375
#define DEPTH_X_OFFSET 1.0
#define DEPTH_Y_OFFSET 1.0
#define REG_X_VAL_SCALE 256.0
#define X_SCALE 2.0 /* 1280 (sensor) / 640 (modo 640x480) */

static int32_t s_table[REG_W * REG_H][2];
static int32_t s_shift[REG_SHIFT_MAX_MM + 1];

// Equivale a freenect_create_dxdy_tables + freenect_init_registration_table:
// a recorrencia calcula dx/dy de cada pixel e a tabela ja sai pronta, sem
// vetores temporarios grandes na pilha.
static void build_registration_table(const RegInfo *info)
{
	const long long AX6 = info->w[1], BX6 = info->w[2], CX2 = info->w[3], DX2 = info->w[4];
	const long long AY6 = info->w[6], BY6 = info->w[7], CY2 = info->w[8], DY2 = info->w[9];

	long long dX0 = (info->w[5] << 13) >> 4;
	long long dY0 = (info->w[10] << 13) >> 4;
	long long dXdX0 = (info->w[17] << 11) >> 3;
	long long dXdY0 = (info->w[18] << 11) >> 3;
	long long dYdX0 = (info->w[19] << 11) >> 3;
	long long dYdY0 = (info->w[20] << 11) >> 3;
	long long dXdXdX0 = (info->w[21] << 5) << 3;
	long long dYdXdX0 = (info->w[22] << 5) << 3;
	long long dYdXdY0 = (info->w[24] << 5) << 3;
	long long dXdXdY0 = (info->w[23] << 5) << 3;
	long long dYdYdX0 = (info->w[26] << 5) << 3;
	long long dYdYdY0 = (info->w[28] << 5) << 3;

	for (int y = 0; y < REG_H; y++) {
		dXdXdX0 += CX2;
		dXdX0 += dYdXdX0 >> 8;
		dYdXdX0 += DX2;

		dX0 += dYdX0 >> 6;
		dYdX0 += dYdYdX0 >> 8;
		dYdYdX0 += BX6;

		dXdXdY0 += CY2;
		dXdY0 += dYdXdY0 >> 8;
		dYdXdY0 += DY2;

		dY0 += dYdY0 >> 6;
		dYdY0 += dYdYdY0 >> 8;
		dYdYdY0 += BY6;

		long long coldXdXdY0 = dXdXdY0, coldXdY0 = dXdY0, coldY0 = dY0;
		long long coldXdXdX0 = dXdXdX0, coldXdX0 = dXdX0, coldX0 = dX0;

		for (int x = 0; x < REG_W; x++) {
			const int index = y * REG_W + x;
			const double dx = (double)coldX0 * (1.0 / 131072.0);
			const double dy = (double)coldY0 * (1.0 / 131072.0);
			double nx = x + dx + DEPTH_X_OFFSET;
			double ny = y + dy + DEPTH_Y_OFFSET;
			if (nx < 0 || ny < 0 || nx >= REG_W || ny >= REG_H)
				nx = 2.0 * REG_W; // fora da imagem, como no libfreenect
			s_table[index][0] = (int32_t)(nx * REG_X_VAL_SCALE);
			s_table[index][1] = (int32_t)ny;

			coldX0 += coldXdX0 >> 6;
			coldXdX0 += coldXdXdX0 >> 8;
			coldXdXdX0 += AX6;

			coldY0 += coldXdY0 >> 6;
			coldXdY0 += coldXdXdY0 >> 8;
			coldXdXdY0 += AY6;
		}
	}
}

// Equivale a freenect_init_depth_to_rgb: deslocamento horizontal por distancia.
static void build_shift_table(const RegZeroPlane *zp)
{
	const double pixel_size = 1.0 / (zp->reference_pixel_size * X_SCALE * S2D_PIXEL_CONST);
	const double between = zp->dcmos_rcmos_distance * pixel_size * S2D_PIXEL_CONST;
	const double reference_px = zp->reference_distance * pixel_size * S2D_PIXEL_CONST;

	s_shift[0] = 0;
	for (int i = 1; i <= REG_SHIFT_MAX_MM; i++) {
		const double current = (double)i * pixel_size;
		const double value = between * (current - reference_px) / current + S2D_CONST_OFFSET;
		s_shift[i] = (int32_t)(value * REG_X_VAL_SCALE);
	}
}

int reg_build(Registration *reg, const RegInfo *info, const RegZeroPlane *zp)
{
	memset(reg, 0, sizeof *reg);
	if (!info || !zp || zp->reference_pixel_size <= 0 || zp->reference_distance == 0)
		return -1;

	build_registration_table(info);
	build_shift_table(zp);

	reg->table = s_table;
	reg->shift = s_shift;
	reg->ready = 1;
	return 0;
}

void reg_depth_to_rgb(const Registration *reg, int dx, int dy, uint16_t mm,
                      int *rgb_x, int *rgb_y)
{
	if (dx < 0)
		dx = 0;
	if (dx >= REG_W)
		dx = REG_W - 1;
	if (dy < 0)
		dy = 0;
	if (dy >= REG_H)
		dy = REG_H - 1;

	if (!reg || !reg->ready) {
		*rgb_x = dx;
		*rgb_y = dy;
		return;
	}

	const int index = dy * REG_W + dx;
	const int32_t shift = mm <= REG_SHIFT_MAX_MM ? reg->shift[mm] : 0;
	const int32_t sx = reg->table[index][0] + shift;
	int rx = (int)(sx / (int)REG_X_VAL_SCALE);
	int ry = reg->table[index][1]; // start_lines = 0 (PR #1274 nao expoe esse campo)
	if (rx < 0)
		rx = 0;
	if (rx >= REG_W)
		rx = REG_W - 1;
	if (ry < 0)
		ry = 0;
	if (ry >= REG_H)
		ry = REG_H - 1;
	*rgb_x = rx;
	*rgb_y = ry;
}
