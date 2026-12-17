// Draw a lit, vertex-coloured cube with VU1 and no ps2gl.
// The EE lights the vertices with math3d and sends the matrix and the
// vertices to VU1 with packet2. The VU1 microcode in cube.vcl transforms
// the vertices and sends them to the GS with XGKICK.
// The D-pad changes the rotation speed about the X and Y axes.

#include <stdio.h>
#include <string.h>

#include <kernel.h>
#include <libpad.h>
#include <loadfile.h>
#include <sifrpc.h>

#include <dma.h>
#include <draw.h>
#include <gif_tags.h>
#include <graph.h>
#include <gs_gp.h>
#include <gs_psm.h>
#include <math3d.h>
#include <packet2.h>
#include <packet2_utils.h>

#define SCREEN_WIDTH 640
#define SCREEN_HEIGHT 448
#define OFFSET_X (2048.0f - SCREEN_WIDTH / 2)
#define OFFSET_Y (2048.0f - SCREEN_HEIGHT / 2)

// The microcode in cube.vcl. vcl makes these labels from ".name vu1Cube".
extern u32 vu1Cube_CodeStart __attribute__((section(".vudata")));
extern u32 vu1Cube_CodeEnd __attribute__((section(".vudata")));

#define VERTEX_COUNT 24
#define INDEX_COUNT 36

// Each face has four vertices with the face normal, so the faces have
// flat lighting and one colour for each corner.
static VECTOR vertices[VERTEX_COUNT] = {
    { -10, 10, -10, 1 }, { -10, 10, 10, 1 }, { 10, 10, 10, 1 }, { 10, 10, -10, 1 },
    { 10, -10, -10, 1 }, { 10, -10, 10, 1 }, { -10, -10, 10, 1 }, { -10, -10, -10, 1 },
    { -10, 10, -10, 1 }, { -10, -10, -10, 1 }, { -10, -10, 10, 1 }, { -10, 10, 10, 1 },
    { 10, 10, 10, 1 }, { 10, -10, 10, 1 }, { 10, -10, -10, 1 }, { 10, 10, -10, 1 },
    { -10, 10, 10, 1 }, { -10, -10, 10, 1 }, { 10, -10, 10, 1 }, { 10, 10, 10, 1 },
    { 10, 10, -10, 1 }, { 10, -10, -10, 1 }, { -10, -10, -10, 1 }, { -10, 10, -10, 1 },
};

static VECTOR normals[VERTEX_COUNT] = {
    { 0, 1, 0, 0 }, { 0, 1, 0, 0 }, { 0, 1, 0, 0 }, { 0, 1, 0, 0 },
    { 0, -1, 0, 0 }, { 0, -1, 0, 0 }, { 0, -1, 0, 0 }, { 0, -1, 0, 0 },
    { -1, 0, 0, 0 }, { -1, 0, 0, 0 }, { -1, 0, 0, 0 }, { -1, 0, 0, 0 },
    { 1, 0, 0, 0 }, { 1, 0, 0, 0 }, { 1, 0, 0, 0 }, { 1, 0, 0, 0 },
    { 0, 0, 1, 0 }, { 0, 0, 1, 0 }, { 0, 0, 1, 0 }, { 0, 0, 1, 0 },
    { 0, 0, -1, 0 }, { 0, 0, -1, 0 }, { 0, 0, -1, 0 }, { 0, 0, -1, 0 },
};

static VECTOR colours[VERTEX_COUNT] = {
    { 1, 0, 0, 1 }, { 1, 1, 0, 1 }, { 1, 1, 1, 1 }, { 1, 0, 1, 1 },
    { 0, 1, 0, 1 }, { 0, 1, 1, 1 }, { 0, 0, 1, 1 }, { 0.2f, 0.2f, 0.2f, 1 },
    { 1, 0, 0, 1 }, { 0.2f, 0.2f, 0.2f, 1 }, { 0, 0, 1, 1 }, { 1, 1, 0, 1 },
    { 1, 1, 1, 1 }, { 0, 1, 1, 1 }, { 0, 1, 0, 1 }, { 1, 0, 1, 1 },
    { 1, 1, 0, 1 }, { 0, 0, 1, 1 }, { 0, 1, 1, 1 }, { 1, 1, 1, 1 },
    { 1, 0, 1, 1 }, { 0, 1, 0, 1 }, { 0.2f, 0.2f, 0.2f, 1 }, { 1, 0, 0, 1 },
};

// Two triangles for each face.
static const int indices[INDEX_COUNT] = {
    0, 1, 2, 0, 2, 3,
    4, 5, 6, 4, 6, 7,
    8, 9, 10, 8, 10, 11,
    12, 13, 14, 12, 14, 15,
    16, 17, 18, 16, 18, 19,
    20, 21, 22, 20, 22, 23,
};

// One ambient light and one directional light.
static VECTOR light_direction[2] = {
    { 0, 0, 0, 0 },
    { 0.577f, -0.577f, -0.577f, 0 },
};
static VECTOR light_colour[2] = {
    { 0.3f, 0.3f, 0.3f, 0 },
    { 1.6f, 1.6f, 1.6f, 0 },
};
static const int light_type[2] = { LIGHT_AMBIENT, LIGHT_DIRECTIONAL };

// VU1 input: 7 quadwords of constants, then 2 quadwords for each of the
// 36 triangle vertices. The layout agrees with the comment in cube.vcl.
#define VU_CONSTANTS 7
#define VU_INPUT_QWORDS (VU_CONSTANTS + 2 * INDEX_COUNT)

typedef struct {
    float x, y, z, w;
} vu_float4;

typedef struct {
    int r, g, b, a;
} vu_int4;

typedef union {
    vu_float4 f;
    vu_int4 i;
    u64 dw[2];
} __attribute__((aligned(16))) vu_qword;

static vu_qword vu_input[VU_INPUT_QWORDS];

static char pad_buf[256] __attribute__((aligned(64)));

static VECTOR temp_normals[VERTEX_COUNT];
static VECTOR temp_lights[VERTEX_COUNT];
static VECTOR temp_colours[VERTEX_COUNT];

// Load the pad modules from ROM and open port 0, slot 0.
static int pad_init(void)
{
    SifInitRpc(0);
    if (SifLoadModule("rom0:SIO2MAN", 0, NULL) < 0)
        return 0;
    if (SifLoadModule("rom0:PADMAN", 0, NULL) < 0)
        return 0;
    padInit(0);
    return padPortOpen(0, 0, pad_buf);
}

// Return the buttons that are pressed now. A set bit is a pressed button.
static unsigned int pad_read(void)
{
    struct padButtonStatus status;
    int state = padGetState(0, 0);

    if (state != PAD_STATE_STABLE && state != PAD_STATE_FINDCTP1)
        return 0;
    if (padRead(0, 0, &status) == 0)
        return 0;
    return 0xffff ^ status.btns;
}

// Put two frame buffers and one depth buffer in GS memory and show the
// first frame buffer.
static void init_gs(framebuffer_t* frame, zbuffer_t* z)
{
    for (int i = 0; i < 2; i++) {
        frame[i].width = SCREEN_WIDTH;
        frame[i].height = SCREEN_HEIGHT;
        frame[i].mask = 0;
        frame[i].psm = GS_PSM_32;
        frame[i].address = graph_vram_allocate(frame[i].width, frame[i].height,
            frame[i].psm, GRAPH_ALIGN_PAGE);
    }

    z->enable = DRAW_ENABLE;
    z->mask = 0;
    z->method = ZTEST_METHOD_GREATER_EQUAL;
    z->zsm = GS_ZBUF_32;
    z->address = graph_vram_allocate(SCREEN_WIDTH, SCREEN_HEIGHT, z->zsm,
        GRAPH_ALIGN_PAGE);

    graph_initialize(frame[0].address, SCREEN_WIDTH, SCREEN_HEIGHT,
        frame[0].psm, 0, 0);
}

// Clear the frame and depth buffers with the GIF (PATH3). The clear writes
// z = 0, so turn the depth test off for the clear.
static void add_clear(packet2_t* packet, framebuffer_t* frame, zbuffer_t* z)
{
    qword_t* q = packet->next;

    q = draw_setup_environment(q, 0, frame, z);
    q = draw_primitive_xyoffset(q, 0, OFFSET_X, OFFSET_Y);
    q = draw_disable_tests(q, 0, z);
    q = draw_clear(q, 0, OFFSET_X, OFFSET_Y, SCREEN_WIDTH, SCREEN_HEIGHT,
        0x18, 0x18, 0x24);
    q = draw_enable_tests(q, 0, z);
    packet2_update(packet, q);
}

// Write a FINISH signal to the GS, to know when the frame is drawn.
static void add_finish(packet2_t* packet)
{
    qword_t* q = packet->next;

    q = draw_finish(q);
    packet2_update(packet, q);
}

// Fill the VU1 input with the matrix, the screen mapping, the GIF tag and
// the lit vertices for this rotation.
static void fill_vu_input(VECTOR rotation)
{
    VECTOR object_position = { 0, 0, 0, 1 };
    VECTOR camera_position = { 0, 0, 100, 1 };
    VECTOR camera_rotation = { 0, 0, 0, 1 };
    MATRIX local_world, local_light, world_view, view_screen, local_screen;

    create_local_world(local_world, object_position, rotation);
    create_local_light(local_light, rotation);
    create_world_view(world_view, camera_position, camera_rotation);
    create_view_screen(view_screen, graph_aspect_ratio(),
        -3.0f, 3.0f, -3.0f, 3.0f, 1.0f, 2000.0f);
    create_local_screen(local_screen, local_world, world_view, view_screen);

    calculate_normals(temp_normals, VERTEX_COUNT, normals, local_light);
    calculate_lights(temp_lights, VERTEX_COUNT, temp_normals,
        light_direction, light_colour, light_type, 2);
    calculate_colours(temp_colours, VERTEX_COUNT, colours, temp_lights);

    // Matrix rows: VU1 computes x * row 0 + y * row 1 + z * row 2 + w * row 3.
    for (int row = 0; row < 4; row++) {
        vu_input[row].f.x = local_screen[row * 4 + 0];
        vu_input[row].f.y = local_screen[row * 4 + 1];
        vu_input[row].f.z = local_screen[row * 4 + 2];
        vu_input[row].f.w = local_screen[row * 4 + 3];
    }

    // Map -1..1 to the GS coordinates that draw_convert_xyz gives, with z
    // in 31 bits so that it fits a signed integer.
    vu_input[4].f = (vu_float4) { 2048.0f, -2048.0f, 1073741824.0f, 0.0f };
    vu_input[5].f = (vu_float4) { 2048.0f, 2048.0f, 1073741824.0f, 0.0f };

    // One packed GIF tag: 36 vertices of a Gouraud-shaded triangle list,
    // RGBAQ and XYZ2 for each vertex.
    vu_input[6].dw[0] = GIF_SET_TAG(INDEX_COUNT, 1, 1,
        GS_SET_PRIM(GS_PRIM_TRIANGLE, 1, 0, 0, 0, 0, 0, 0, 0),
        GIF_FLG_PACKED, 2);
    vu_input[6].dw[1] = (u64)GIF_REG_RGBAQ | ((u64)GIF_REG_XYZ2 << 4);

    for (int i = 0; i < INDEX_COUNT; i++) {
        int v = indices[i];
        vu_qword* pos = &vu_input[VU_CONSTANTS + 2 * i];
        vu_qword* col = pos + 1;

        pos->f = (vu_float4) { vertices[v][0], vertices[v][1], vertices[v][2], 1.0f };
        col->i.r = (int)(temp_colours[v][0] * 128.0f);
        col->i.g = (int)(temp_colours[v][1] * 128.0f);
        col->i.b = (int)(temp_colours[v][2] * 128.0f);
        col->i.a = 0x80;
    }
}

int main(int argc, char* argv[])
{
    (void)argc;
    (void)argv;

    framebuffer_t frame[2];
    zbuffer_t z;
    VECTOR rotation = { 0, 0, 0, 1 };
    float speed_x = 0.01f, speed_y = 0.02f;
    unsigned int old_buttons = 0;
    int context = 1;

    if (!pad_init())
        printf("cube-vu1: pad is not available\n");

    dma_channel_initialize(DMA_CHANNEL_GIF, NULL, 0);
    dma_channel_initialize(DMA_CHANNEL_VIF1, NULL, 0);
    dma_channel_fast_waits(DMA_CHANNEL_GIF);
    dma_channel_fast_waits(DMA_CHANNEL_VIF1);

    init_gs(frame, &z);

    packet2_t* gif_packet = packet2_create(64, P2_TYPE_NORMAL, P2_MODE_NORMAL, 0);
    packet2_t* vif_packet = packet2_create(32, P2_TYPE_NORMAL, P2_MODE_CHAIN, 1);

    // Upload the microcode to VU1 micro memory at address 0.
    u32 code_qwords = packet2_utils_get_packet_size_for_program(
        &vu1Cube_CodeStart, &vu1Cube_CodeEnd);
    packet2_t* code_packet = packet2_create(code_qwords + 2, P2_TYPE_NORMAL,
        P2_MODE_CHAIN, 1);
    packet2_vif_add_micro_program(code_packet, 0, &vu1Cube_CodeStart,
        &vu1Cube_CodeEnd);
    packet2_utils_vu_add_end_tag(code_packet);
    dma_channel_send_packet2(code_packet, DMA_CHANNEL_VIF1, 1);
    dma_channel_wait(DMA_CHANNEL_VIF1, 0);
    packet2_free(code_packet);

    for (;;) {
        unsigned int buttons = pad_read();
        unsigned int pushed = buttons & ~old_buttons;
        old_buttons = buttons;

        if (pushed & PAD_UP)
            speed_x -= 0.01f;
        if (pushed & PAD_DOWN)
            speed_x += 0.01f;
        if (pushed & PAD_LEFT)
            speed_y -= 0.01f;
        if (pushed & PAD_RIGHT)
            speed_y += 0.01f;
        rotation[0] += speed_x;
        rotation[1] += speed_y;

        fill_vu_input(rotation);

        // Clear the frame buffer that is not on the screen.
        packet2_reset(gif_packet, 0);
        add_clear(gif_packet, &frame[context], &z);
        dma_channel_send_packet2(gif_packet, DMA_CHANNEL_GIF, 1);
        dma_wait_fast();

        // Send the input to VU1 and start the microcode. The last FLUSH
        // waits until the microcode ends and its XGKICK is done.
        packet2_reset(vif_packet, 0);
        packet2_utils_vu_add_unpack_data(vif_packet, 0, vu_input,
            VU_INPUT_QWORDS, 0);
        packet2_utils_vu_add_start_program(vif_packet, 0);
        packet2_chain_open_end(vif_packet, 0, 0);
        packet2_vif_flush(vif_packet, 0);
        packet2_vif_nop(vif_packet, 0);
        packet2_chain_close_tag(vif_packet);
        dma_channel_send_packet2(vif_packet, DMA_CHANNEL_VIF1, 1);
        dma_channel_wait(DMA_CHANNEL_VIF1, 0);

        // Wait until the GS has drawn the frame.
        packet2_reset(gif_packet, 0);
        add_finish(gif_packet);
        dma_channel_send_packet2(gif_packet, DMA_CHANNEL_GIF, 1);
        dma_wait_fast();
        draw_wait_finish();

        // Show the new frame at the next vertical blank.
        graph_wait_vsync();
        graph_set_framebuffer_filtered(frame[context].address,
            frame[context].width, frame[context].psm, 0, 0);
        context ^= 1;
    }

    return 0;
}
