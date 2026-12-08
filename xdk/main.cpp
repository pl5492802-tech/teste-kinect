// KINECT XDK TESTE - RASCUNHO escrito SEM o XDK a mao.
// Os nomes da API NUI vem da minha memoria e podem precisar de ajuste.
//
// Cor da tela:
//   VERMELHO = NuiInitialize falhou (Kinect nao inicializou)
//   AMARELO  = Kinect inicializou, nenhum corpo rastreado
//   VERDE    = corpo rastreado
//   AZUL     = corpo rastreado com uma mao acima da cabeca
// BACK = sair. O log fica em game:\kinect_xdk.log (e na saida de debug).
#include <xtl.h>
#include <stdio.h>
#include <stdarg.h>
#include <nui.h>  // <-- se der erro de arquivo nao encontrado, troque pelo header NUI do seu XDK

static void Log(const char* fmt, ...)
{
	char buf[256];
	va_list args;
	va_start(args, fmt);
	_vsnprintf(buf, sizeof buf - 2, fmt, args);
	va_end(args);
	buf[sizeof buf - 2] = 0;
	OutputDebugString(buf);
	OutputDebugString("\n");
	FILE* f = fopen("game:\\kinect_xdk.log", "a");
	if (f) {
		fprintf(f, "%s\n", buf);
		fclose(f);
	}
}

void __cdecl main()
{
	IDirect3D9* d3d = Direct3DCreate9(D3D_SDK_VERSION);
	D3DPRESENT_PARAMETERS pp;
	ZeroMemory(&pp, sizeof pp);
	pp.BackBufferWidth = 1280;
	pp.BackBufferHeight = 720;
	pp.BackBufferFormat = D3DFMT_X8R8G8B8;
	pp.BackBufferCount = 1;
	pp.EnableAutoDepthStencil = FALSE;
	pp.SwapEffect = D3DSWAPEFFECT_DISCARD;
	pp.PresentationInterval = D3DPRESENT_INTERVAL_ONE;

	IDirect3DDevice9* dev = NULL;
	if (!d3d || FAILED(d3d->CreateDevice(0, D3DDEVTYPE_HAL, NULL, D3DCREATE_HARDWARE_VERTEXPROCESSING, &pp, &dev))) {
		Log("Direct3D falhou");
		return;
	}

	// --- Kinect (API oficial NUI) ---
	HRESULT hr = NuiInitialize(NUI_INITIALIZE_FLAG_USES_SKELETON | NUI_INITIALIZE_FLAG_USES_COLOR
		| NUI_INITIALIZE_FLAG_USES_DEPTH);
	Log("NuiInitialize: %08X", (unsigned)hr);
	const bool ok = SUCCEEDED(hr);
	if (ok) {
		hr = NuiSkeletonTrackingEnable(NULL, 0);
		Log("NuiSkeletonTrackingEnable: %08X", (unsigned)hr);
	}

	const D3DCOLOR RED = D3DCOLOR_XRGB(200, 30, 30);
	const D3DCOLOR YELLOW = D3DCOLOR_XRGB(220, 200, 30);
	const D3DCOLOR GREEN = D3DCOLOR_XRGB(30, 180, 60);
	const D3DCOLOR BLUE = D3DCOLOR_XRGB(30, 90, 220);

	D3DCOLOR color = ok ? YELLOW : RED;
	D3DCOLOR last = 0;
	NUI_SKELETON_FRAME frame;

	for (;;) {
		XINPUT_STATE pad;
		ZeroMemory(&pad, sizeof pad);
		if (XInputGetState(0, &pad) == ERROR_SUCCESS && (pad.Gamepad.wButtons & XINPUT_GAMEPAD_BACK))
			break;

		if (ok) {
			hr = NuiSkeletonGetNextFrame(0, &frame);
			if (hr == S_OK) {
				color = YELLOW;
				for (int i = 0; i < NUI_SKELETON_COUNT; i++) {
					if (frame.SkeletonData[i].eTrackingState != NUI_SKELETON_TRACKED)
						continue;
					const Vector4* p = frame.SkeletonData[i].SkeletonPositions;
					color = GREEN;
					if (p[NUI_SKELETON_POSITION_HAND_LEFT].y > p[NUI_SKELETON_POSITION_HEAD].y
						|| p[NUI_SKELETON_POSITION_HAND_RIGHT].y > p[NUI_SKELETON_POSITION_HEAD].y)
						color = BLUE;
					break;
				}
			}
		}
		if (color != last) {
			Log("cor da tela: %s", color == RED ? "vermelho" : color == YELLOW ? "amarelo" : color == GREEN ? "verde" : "azul");
			last = color;
		}

		dev->Clear(0, NULL, D3DCLEAR_TARGET, color, 1.0f, 0);
		dev->Present(NULL, NULL, NULL, NULL);
	}

	if (ok)
		NuiShutdown();
}
