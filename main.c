// KINECT TESTE 2: camera, profundidade, mapeamento do corpo e movimentos.
// EXPERIMENTAL: o formato de PsCamDeviceRequest vem do emulador Xenia
// (xenia-canary, pull request 1274) e nunca foi provado por nos num console.
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "register.h"
#include "track.h"
#include "xsdk/gpu.h"
#include "xsdk/kernel.h"
#include "xsdk/log.h"
#include "xsdk/present.h"
#include "xsdk/text.h"
#include "xsdk/texture.h"

enum {
	ORDINAL_PSCAM = 0x30D,
	BLOCK_BYTES = 0x2000,
	CAM_W = 640,
	CAM_H = 480,
	SCREEN_W = 1280,
	VIEW_Y = 220,
	STREAM_COLOR = 2,
	STREAM_DEPTH = 4,
};

typedef uint32_t (*PsCamFn)(void *request);
static PsCamFn pscam;

// Um pedido: bloco de comando e o que o aviso do sistema devolveu.
typedef struct {
	uint32_t *block;
	uint8_t *buffer;
	uint32_t size;
	volatile uint32_t done, status;
	bool waiting;
	uint32_t frames;
} Request;

static Request setup, depth, color;

// Calibracao lida da camera: codigo 24 = tabela raw -> mm; codigo 14 =
// registro que alinha a imagem de profundidade com a camera de cor.
static uint16_t *depth_table; // 8192 entradas, memoria fisica NOCACHE
static int depth_table_ok;    // 1 somente se o codigo 24 preencheu a tabela
static Registration reg;
static int reg_ready;

// O sistema chama isto quando um pedido termina, talvez em nivel de
// interrupcao: so guarda numeros.
static void on_done(void *block, uint32_t status, uint32_t bytes)
{
	(void)bytes;
	Request *r = block == depth.block ? &depth : block == color.block ? &color : &setup;
	r->status = status;
	r->done = 1;
}

static char message[4][110];

static void say(int line, const char *text)
{
	snprintf(message[line], sizeof message[line], "%s", text);
	xsdk_log_write("%s", text);
}

static void wait_ms(int ms)
{
	const int64_t interval = -(int64_t)ms * 10000;
	KeDelayExecutionThread(0, 0, &interval);
}

// Memoria fisica sem cache, para ler o que o driver escrever.
static void *physical(uint32_t bytes)
{
	void *p = MmAllocatePhysicalMemoryEx(0, bytes, PAGE_READWRITE | PAGE_NOCACHE, 0, 0xFFFFFFFF, 0x1000);
	if (p)
		memset(p, 0, bytes);
	return p;
}

static void prepare(Request *r, uint32_t code)
{
	memset(r->block, 0, BLOCK_BYTES);
	r->block[0] = code;
	r->block[5] = (uint32_t)(uintptr_t)on_done; // 0x14
	r->done = 0;
}

// Envia um comando de preparo e espera ate 1 segundo.
// field2/field3 preenchem block[2] e block[3] (usados pelos codigos 14 e 24).
static uint32_t command_ex(uint32_t code, uint32_t field2, uint32_t field3, bool fields)
{
	prepare(&setup, code);
	if (fields) {
		setup.block[2] = field2;
		setup.block[3] = field3;
	}
	xsdk_log_write("comando %u...", (unsigned)code); // antes, caso trave
	uint32_t status = pscam(setup.block);
	if (status == 0x103) {
		for (int i = 0; i < 100 && !setup.done; i++)
			wait_ms(10);
		if (setup.done)
			status = setup.status;
	}
	xsdk_log_write("comando %u: %08X dado %08X", (unsigned)code, (unsigned)status, (unsigned)setup.block[1]);
	return status;
}

static uint32_t command(uint32_t code)
{
	return command_ex(code, 0, 0, false);
}

static bool start_camera(void)
{
	char text[110];
	HANDLE kernel = 0;
	void *address = 0;
	if (XexGetModuleHandle("xboxkrnl.exe", &kernel) != 0
		|| !NT_SUCCESS(XexGetProcedureAddress(kernel, ORDINAL_PSCAM, &address)) || !address) {
		say(1, "FALHOU: o sistema nao tem a funcao da camera");
		return false;
	}
	pscam = (PsCamFn)address;
	setup.block = physical(BLOCK_BYTES);
	depth.block = physical(BLOCK_BYTES);
	color.block = physical(BLOCK_BYTES);
	depth.size = CAM_W * CAM_H * 2;
	color.size = CAM_W * CAM_H;
	depth.buffer = physical(depth.size);
	color.buffer = physical(color.size);
	if (!setup.block || !depth.block || !color.block || !depth.buffer || !color.buffer) {
		say(1, "FALHOU: sem memoria");
		return false;
	}
	const uint32_t s0 = command(0);
	const uint32_t state = setup.block[1];
	// DIAGNOSTICO: mostra o bloco devolvido pelo comando 0 e NAO desiste,
	// para ver o que os outros comandos respondem (o layout e nao provado).
	{
		char dump[110];
		snprintf(dump, sizeof dump, "c0 %08X | %08X %08X %08X %08X %08X", (unsigned)s0, (unsigned)setup.block[1],
			(unsigned)setup.block[2], (unsigned)setup.block[3], (unsigned)setup.block[4], (unsigned)setup.block[6]);
		say(1, dump);
		if (state == 0)
			xsdk_log_write("AVISO: estado 0 (camera nao encontrada?), seguindo mesmo assim");
	}
	const uint32_t s27 = command(27);
	const uint32_t s13 = command(13);
	xsdk_log_write("c27 %08X c13 %08X", (unsigned)s27, (unsigned)s13);
	const uint8_t *version = (const uint8_t *)setup.block + 4;
	const unsigned major = version[0], minor = version[1];

	// Codigo 24: tabela do proprio sensor (raw 11 bits -> milimetros).
	// Sem ela a formula aproximada gera distancias erradas e o recorte do
	// corpo (600..3500 mm) pode pegar fundo ou perder a pessoa.
	uint32_t s24 = 0;
	depth_table_ok = 0;
	depth_table = physical(8192 * sizeof(uint16_t));
	if (depth_table) {
		s24 = command_ex(24, (uint32_t)(uintptr_t)depth_table, 8192, true);
		depth_table_ok = (s24 == 0);
	} else {
		say(1, "AVISO: sem memoria para a tabela de profundidade");
	}

	uint32_t s14 = 0;
	if (major > 5 || (major == 5 && minor >= 1))
		s14 = command(14);

	// Codigo 14: calibracao de registro (profundidade -> camera de cor).
	reg_ready = 0;
	if (s14 == 0) {
		RegInfo info;
		RegZeroPlane zp;
		for (int i = 0; i < REG_INFO_WORDS; i++)
			info.w[i] = (int32_t)setup.block[2 + i];
		const uint8_t *b = (const uint8_t *)setup.block;
		memcpy(&zp.reference_distance, b + 0x1088, sizeof zp.reference_distance);
		memcpy(&zp.reference_pixel_size, b + 0x1090, sizeof zp.reference_pixel_size);
		memcpy(&zp.dcmos_rcmos_distance, b + 0x10A8, sizeof zp.dcmos_rcmos_distance);
		if (zp.dcmos_rcmos_distance <= 0.0)
			zp.dcmos_rcmos_distance = 2.4; // libfreenect usa 2.4 cm entre as cameras
		reg_ready = reg_build(&reg, &info, &zp) == 0;
	}

	const uint32_t s25 = command(25);
	snprintf(text, sizeof text, "estado %u v%u.%u c24 %08X c14 %08X reg %s c25 %08X", (unsigned)state,
		major, minor, (unsigned)s24, (unsigned)s14, reg_ready ? "ok" : "sem", (unsigned)s25);
	say(1, text);
	return true;
}

static void ask_frame(Request *r, uint32_t stream)
{
	prepare(r, 5);
	r->block[6] = stream;                          // 0x18
	r->block[7] = (uint32_t)(uintptr_t)r->buffer; // 0x1C
	r->block[8] = r->size;                         // 0x20
	r->waiting = true;
	const uint32_t status = pscam(r->block);
	if (status != 0x103 && status != 0 && !r->done) {
		r->waiting = false;
		char text[110];
		snprintf(text, sizeof text, "pedido de imagem %u recusado: %08X", (unsigned)stream, (unsigned)status);
		say(2, text);
	}
}

// ---------------- desenho ----------------

static uint32_t canvas[CAM_H][SCREEN_W]; // bytes B,G,R,A
static uint16_t raw_to_mm[2048];
static uint16_t small_mm[TW * TH];
static uint8_t mask[TW * TH];
static Body body;

// Prefere a tabela real do sensor (codigo 24); cai na formula aproximada.
static uint16_t raw_mm(uint16_t raw)
{
	raw &= 2047;
	if (depth_table_ok)
		return depth_table[raw];
	return raw_to_mm[raw];
}

static void put(int x, int y, uint32_t argb)
{
	if (x >= 0 && x < SCREEN_W && y >= 0 && y < CAM_H)
		canvas[y][x] = __builtin_bswap32(argb);
}

static void dot(int cx, int cy, int radius, uint32_t argb)
{
	for (int y = -radius; y <= radius; y++)
		for (int x = -radius; x <= radius; x++)
			if (x * x + y * y <= radius * radius)
				put(cx + x, cy + y, argb);
}

static void bone(Point a, Point b)
{
	for (int i = 0; i <= 64; i++)
		dot(640 + (a.x + (b.x - a.x) * i / 64) * 4, (a.y + (b.y - a.y) * i / 64) * 4, 3, 0xFFFFFFFF);
}

// Esquerda: camera colorida, espelhada. Mosaico de Bayer GRBG.
static void draw_color(void)
{
	for (int y = 0; y < CAM_H; y += 2) {
		const uint8_t *a = color.buffer + y * CAM_W;
		const uint8_t *b = a + CAM_W;
		for (int x = 0; x < CAM_W; x += 2) {
			const uint32_t argb = 0xFF000000u | (uint32_t)a[x + 1] << 16 | (uint32_t)a[x] << 8 | b[x];
			const int mx = CAM_W - 2 - x;
			put(mx, y, argb);
			put(mx + 1, y, argb);
			put(mx, y + 1, argb);
			put(mx + 1, y + 1, argb);
		}
	}
}

// Direita: profundidade, silhueta em verde e o mapeamento por cima.
static void draw_depth(void)
{
	const uint16_t *raw = (const uint16_t *)depth.buffer;
	for (int y = 0; y < TH; y++)
		for (int x = 0; x < TW; x++)
			small_mm[y * TW + x] = raw_mm(raw[y * 4 * CAM_W + (CAM_W - 1 - x * 4)]);
	track_body(small_mm, mask, &body);
	for (int y = 0; y < TH; y++)
		for (int x = 0; x < TW; x++) {
			const int d = small_mm[y * TW + x];
			int shade = d ? 255 - d / 18 : 0;
			if (shade < 0)
				shade = 0;
			uint32_t argb = 0xFF000000u | (uint32_t)shade * 0x010101u;
			if (mask[y * TW + x])
				argb = 0xFF000000u | (uint32_t)(80 + shade * 2 / 3) << 8;
			for (int j = 0; j < 4; j++)
				for (int i = 0; i < 4; i++)
					put(640 + x * 4 + i, y * 4 + j, argb);
		}
	if (!body.found)
		return;
	bone(body.head, body.neck);
	bone(body.neck, body.hip);
	bone(body.neck, body.left_hand);
	bone(body.neck, body.right_hand);
	bone(body.hip, body.left_foot);
	bone(body.hip, body.right_foot);
	dot(640 + body.head.x * 4, body.head.y * 4, 18, 0xFFFFD000);
	dot(640 + body.left_hand.x * 4, body.left_hand.y * 4, 12, 0xFF00B0FF);
	dot(640 + body.right_hand.x * 4, body.right_hand.y * 4, 12, 0xFFFF4040);
}

// Ponto do corpo (coordenadas pequenas, espelhadas, da profundidade) ->
// coordenada do painel de cor, usando a calibracao do codigo 14.
static void color_point(Point p, int *out_x, int *out_y)
{
	const int raw_x = CAM_W - 1 - (p.x * 4 + 2);
	const int raw_y = p.y * 4 + 2;
	const uint16_t mm = small_mm[p.y * TW + p.x];
	int gx, gy;
	reg_depth_to_rgb(&reg, raw_x, raw_y, mm, &gx, &gy);
	*out_x = CAM_W - 1 - gx; // a tela de cor tambem fica espelhada
	*out_y = gy;
}

static void bone_color(Point a, Point b)
{
	int ax, ay, bx, by;
	color_point(a, &ax, &ay);
	color_point(b, &bx, &by);
	for (int i = 0; i <= 24; i++)
		dot(ax + (bx - ax) * i / 24, ay + (by - ay) * i / 24, 2, 0xFF60FF60);
}

static void dot_color(Point p, int radius, uint32_t argb)
{
	int x, y;
	color_point(p, &x, &y);
	dot(x, y, radius, argb);
}

// Esqueleto por cima da camera de cor, alinhado pela calibracao da camera.
static void draw_color_body(void)
{
	bone_color(body.head, body.neck);
	bone_color(body.neck, body.hip);
	bone_color(body.neck, body.left_hand);
	bone_color(body.neck, body.right_hand);
	bone_color(body.hip, body.left_foot);
	bone_color(body.hip, body.right_foot);
	dot_color(body.head, 8, 0xFFFFD000);
	dot_color(body.left_hand, 6, 0xFF00B0FF);
	dot_color(body.right_hand, 6, 0xFFFF4040);
}

static const char *movement(void)
{
	if (!body.found)
		return "Ninguem detectado: fique a 2 metros, corpo inteiro";
	if (body.left_up && body.right_up)
		return "MOVIMENTO: DUAS MAOS LEVANTADAS";
	if (body.left_up)
		return "MOVIMENTO: MAO ESQUERDA LEVANTADA";
	if (body.right_up)
		return "MOVIMENTO: MAO DIREITA LEVANTADA";
	if (body.left_open && body.right_open)
		return "MOVIMENTO: BRACOS ABERTOS";
	if (body.left_open)
		return "MOVIMENTO: BRACO ESQUERDO ABERTO";
	if (body.right_open)
		return "MOVIMENTO: BRACO DIREITO ABERTO";
	return "Corpo detectado";
}

int main(void)
{
	uint32_t width = 0, height = 0;
	if (!NT_SUCCESS(xsdk_gpu_open()))
		return 1;
	if (!NT_SUCCESS(xsdk_present_open(XSDK_DISPLAY_720P, 2, 1, &width, &height)))
		return 1;
	if (!NT_SUCCESS(xsdk_text_open()))
		return 1;
	XsdkTexture screen;
	if (width != SCREEN_W || !NT_SUCCESS(xsdk_texture_init(&screen, XSDK_FORMAT_A8R8G8B8, width, height, 1, true))) {
		xsdk_log_write("tela inesperada: %ux%u", (unsigned)width, (unsigned)height);
		return 1;
	}
	// Distancia aproximada do sensor do Kinect v1 (formula da comunidade OpenKinect).
	for (int r = 1; r < 2047; r++) {
		const float metres = 0.1236f * tanf((float)r / 2842.5f + 1.1863f);
		raw_to_mm[r] = metres > 0 && metres < 10 ? (uint16_t)(metres * 1000) : 0;
	}
	say(0, "KINECT TESTE 2    A = ligar a camera    BACK = sair");

	bool on = false, tried = false;
	uint16_t old = 0;
	uint32_t idle = 0;
	for (;;) {
		INPUT_STATE input = { 0 };
		uint16_t now = 0;
		if (XamInputGetState(0, 0, &input) == ERROR_SUCCESS)
			now = input.gamepad.buttons;
		if (now & INPUT_GAMEPAD_BACK)
			break;
		if (!tried && (now & ~old & INPUT_GAMEPAD_A)) {
			tried = true;
			on = start_camera();
		}
		old = now;

		if (on) {
			idle++;
			if (!depth.waiting)
				ask_frame(&depth, STREAM_DEPTH);
			if (!color.waiting)
				ask_frame(&color, STREAM_COLOR);
			if (color.waiting && color.done) {
				if (color.status == 0) {
					draw_color();
					if (body.found && reg_ready)
						draw_color_body(); // linhas alinhadas sobre a pessoa da camera
					color.frames++;
					idle = 0;
					color.waiting = false;
				} else {
					char text[110];
					snprintf(text, sizeof text, "erro na camera colorida: %08X", (unsigned)color.status);
					say(2, text);
					color.done = 0; // nao repete o pedido
				}
			}
			if (depth.waiting && depth.done) {
				if (depth.status == 0) {
					draw_depth();
					depth.frames++;
					idle = 0;
					depth.waiting = false;
				} else {
					char text[110];
					snprintf(text, sizeof text, "erro na profundidade: %08X", (unsigned)depth.status);
					say(2, text);
					depth.done = 0;
				}
			}
			snprintf(message[3], sizeof message[3], "imagens: cor %u  profundidade %u%s", (unsigned)color.frames,
				(unsigned)depth.frames, idle > 180 ? "  (PARADO: mande o .log)" : "");
		}

		uint32_t address;
		if (!NT_SUCCESS(xsdk_present_begin(&address, 5000)))
			break;
		xsdk_gpu_set_target(width, height);
		for (int i = 0; i < 4; i++)
			xsdk_text_draw(40, 24 + i * 36, i == 1 ? 1 : 2, 0xFFFFFFFF, message[i]);
		if (on)
			xsdk_text_draw(40, 170, 2, 0xFF40FF80, movement());
		xsdk_gpu_resolve(address, width, height, 0xFF102840);
		// A imagem vai por cima, escrita pela CPU depois que a GPU terminar.
		if (on && NT_SUCCESS(xsdk_gpu_wait(xsdk_gpu_fence(), 1000))) {
			xsdk_texture_attach(&screen, xsdk_present_pixels(address));
			xsdk_texture_upload_rows(&screen, 0, VIEW_Y, CAM_H, canvas, sizeof canvas[0]);
		}
		xsdk_present_end();
	}

	if (on) {
		command(2); // parar a camera
		wait_ms(500);
	}
	xsdk_text_close();
	xsdk_present_close();
	xsdk_gpu_close();
	// Os blocos nao sao liberados: um pedido pendente ainda poderia escrever neles.
	return 0;
}
