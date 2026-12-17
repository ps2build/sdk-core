// Draw a lit, vertex-coloured cube with the GS and no ps2gl.
// The EE transforms and lights the vertices with math3d. draw writes GIF
// packets into a packet2 buffer, and DMA sends the buffer to the GS.
// The D-pad changes the rotation speed about the X and Y axes.

#include <stdio.h>
#include <string.h>

#include <kernel.h>
#include <libpad.h>
#include <loadfile.h>
#include <sifrpc.h>

#include <dma.h>
#include <draw.h>
#include <draw3d.h>
#include <graph.h>
#include <gs_psm.h>
#include <math3d.h>
#include <packet2.h>

#define SCREEN_WIDTH 640
#define SCREEN_HEIGHT 448
#define OFFSET_X (2048.0f - SCREEN_WIDTH / 2)
#define OFFSET_Y (2048.0f - SCREEN_HEIGHT / 2)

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

static char pad_buf[256] __attribute__((aligned(64)));

static VECTOR temp_normals[VERTEX_COUNT];
static VECTOR temp_lights[VERTEX_COUNT];
static VECTOR temp_colours[VERTEX_COUNT];
static VECTOR temp_vertices[VERTEX_COUNT];
static xyz_t xyz[VERTEX_COUNT];
static color_t rgbaq[VERTEX_COUNT];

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

// Write the drawing environment for one frame buffer into the packet.
static void add_environment(packet2_t* packet, framebuffer_t* frame, zbuffer_t* z)
{
    qword_t* q = packet->next;

    q = draw_setup_environment(q, 0, frame, z);
    q = draw_primitive_xyoffset(q, 0, OFFSET_X, OFFSET_Y);
    packet2_update(packet, q);
}

// Write the clear and the cube triangles into the packet.
static void add_cube(packet2_t* packet, zbuffer_t* z)
{
    prim_t prim = {
        .type = PRIM_TRIANGLE,
        .shading = PRIM_SHADE_GOURAUD,
        .mapping = DRAW_DISABLE,
        .fogging = DRAW_DISABLE,
        .blending = DRAW_DISABLE,
        .antialiasing = DRAW_DISABLE,
        .mapping_type = PRIM_MAP_ST,
        .colorfix = PRIM_UNFIXED,
    };
    color_t colour = { .r = 0x80, .g = 0x80, .b = 0x80, .a = 0x80, .q = 1.0f };
    qword_t* q = packet->next;

    // The clear writes z = 0. Turn the depth test off for the clear, or
    // GREATER_EQUAL rejects it wherever the previous frame wrote depth.
    q = draw_disable_tests(q, 0, z);
    q = draw_clear(q, 0, OFFSET_X, OFFSET_Y, SCREEN_WIDTH, SCREEN_HEIGHT,
        0x18, 0x18, 0x24);
    q = draw_enable_tests(q, 0, z);
    q = draw_prim_start(q, 0, &prim, &colour);
    for (int i = 0; i < INDEX_COUNT; i++) {
        q->dw[0] = rgbaq[indices[i]].rgbaq;
        q->dw[1] = xyz[indices[i]].xyz;
        q++;
    }
    q = draw_prim_end(q, 2, DRAW_RGBAQ_REGLIST);
    q = draw_finish(q);
    packet2_update(packet, q);
}

// Transform and light the vertices for this rotation.
static void transform(VECTOR rotation)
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
    calculate_vertices(temp_vertices, VERTEX_COUNT, vertices, local_screen);

    draw_convert_xyz(xyz, 2048, 2048, 32, VERTEX_COUNT,
        (vertex_f_t*)temp_vertices);
    draw_convert_rgbq(rgbaq, VERTEX_COUNT, (vertex_f_t*)temp_vertices,
        (color_f_t*)temp_colours, 0x80);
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
        printf("cube: pad is not available\n");

    dma_channel_initialize(DMA_CHANNEL_GIF, NULL, 0);
    dma_channel_fast_waits(DMA_CHANNEL_GIF);

    init_gs(frame, &z);

    packet2_t* packet = packet2_create(256, P2_TYPE_NORMAL, P2_MODE_NORMAL, 0);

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

        transform(rotation);

        // Draw into the frame buffer that is not on the screen.
        packet2_reset(packet, 0);
        add_environment(packet, &frame[context], &z);
        add_cube(packet, &z);
        dma_channel_send_packet2(packet, DMA_CHANNEL_GIF, 1);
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
