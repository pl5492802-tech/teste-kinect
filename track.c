// Estimativa simples: a pessoa e o maior objeto perto do sensor. Cabeca e o
// topo, maos sao os pontos mais afastados para os lados. NAO e o esqueleto da
// Microsoft: maos na frente do corpo nao sao separadas.
#include "track.h"
#include <string.h>

enum { NEAR_MM = 600, FAR_MM = 3500, JUMP_MM = 150, MIN_PIXELS = 400 };

void track_body(const uint16_t mm[TW * TH], uint8_t mask[TW * TH], Body *body)
{
	static uint8_t seen[TW * TH];
	static int queue[TW * TH], best[TW * TH];
	int best_count = 0;
	long best_depth = 0;
	memset(seen, 0, sizeof seen);
	memset(mask, 0, TW * TH);
	memset(body, 0, sizeof *body);
	// Junta vizinhos com profundidade parecida; fica o objeto grande mais perto.
	for (int start = 0; start < TW * TH; start++) {
		if (seen[start] || mm[start] < NEAR_MM || mm[start] > FAR_MM)
			continue;
		int head = 0, tail = 0;
		long sum = 0;
		queue[tail++] = start;
		seen[start] = 1;
		while (head < tail) {
			const int p = queue[head++];
			const int x = p % TW, y = p / TW;
			sum += mm[p];
			const int next[4] = { x > 0 ? p - 1 : -1, x < TW - 1 ? p + 1 : -1, y > 0 ? p - TW : -1,
				y < TH - 1 ? p + TW : -1 };
			for (int i = 0; i < 4; i++) {
				const int n = next[i];
				if (n < 0 || seen[n] || mm[n] < NEAR_MM || mm[n] > FAR_MM)
					continue;
				const int diff = (int)mm[n] - (int)mm[p];
				if (diff > JUMP_MM || diff < -JUMP_MM)
					continue;
				seen[n] = 1;
				queue[tail++] = n;
			}
		}
		if (tail >= MIN_PIXELS && (best_count == 0 || sum / tail < best_depth)) {
			best_count = tail;
			best_depth = sum / tail;
			memcpy(best, queue, (size_t)tail * sizeof best[0]);
		}
	}
	if (!best_count)
		return;

	long sx = 0;
	int top = TH, bottom = 0;
	for (int i = 0; i < best_count; i++) {
		const int p = best[i];
		mask[p] = 1;
		sx += p % TW;
		if (p / TW < top)
			top = p / TW;
		if (p / TW > bottom)
			bottom = p / TW;
	}
	const int cx = (int)(sx / best_count);
	const int tall = bottom - top + 1;

	// Cabeca: o topo da coluna central (assim uma mao levantada nao vira cabeca).
	int head_y = TH;
	for (int i = 0; i < best_count; i++) {
		const int x = best[i] % TW, y = best[i] / TW;
		if (x >= cx - 7 && x <= cx + 7 && y < head_y)
			head_y = y;
	}
	if (head_y == TH)
		head_y = top;

	Point left = { cx, head_y }, right = { cx, head_y };
	Point lfoot = { cx, bottom }, rfoot = { cx, bottom };
	for (int i = 0; i < best_count; i++) {
		const Point q = { best[i] % TW, best[i] / TW };
		if (q.x < left.x)
			left = q;
		if (q.x > right.x)
			right = q;
		if (q.y >= bottom - 4) {
			if (q.x < lfoot.x)
				lfoot = q;
			if (q.x > rfoot.x)
				rfoot = q;
		}
	}
	// Mao levantada: o ponto mais alto de cada lado, longe da coluna central.
	Point ltop = { cx, TH }, rtop = { cx, TH };
	for (int i = 0; i < best_count; i++) {
		const Point q = { best[i] % TW, best[i] / TW };
		if (q.x < cx - 10 && q.y < ltop.y)
			ltop = q;
		if (q.x > cx + 10 && q.y < rtop.y)
			rtop = q;
	}
	const bool lraised = ltop.y < head_y + 6, rraised = rtop.y < head_y + 6;
	if (lraised)
		left = ltop;
	if (rraised)
		right = rtop;
	body->found = true;
	body->pixels = best_count;
	body->head = (Point){ cx, head_y + 6 };
	body->neck = (Point){ cx, head_y + tall / 6 };
	body->hip = (Point){ cx, head_y + (bottom - head_y) * 11 / 20 };
	body->left_hand = left;
	body->right_hand = right;
	body->left_foot = lfoot;
	body->right_foot = rfoot;
	body->left_up = lraised;
	body->right_up = rraised;
	body->left_open = !body->left_up && cx - left.x > tall / 3;
	body->right_open = !body->right_up && right.x - cx > tall / 3;
}
