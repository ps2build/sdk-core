; Transform the cube vertices on VU1 and send them to the GS.
;
; VU1 data memory, in quadwords:
;   0..3    local-to-screen matrix, one row for each quadword
;   4       screen scale (x, y, z)
;   5       screen offset (x, y, z)
;   6       GIF tag for the output packet
;   7..78   36 vertices, 2 quadwords each: position (x, y, z, 1), colour (r, g, b, a)
;   100..   output packet: the GIF tag, then RGBAQ and XYZ2 for each vertex

     .init_vf_all
     .init_vi_all

     .name          vu1Cube

     --enter
     --endenter

     lq.xyzw        mvp[0], 0(vi00)
     lq.xyzw        mvp[1], 1(vi00)
     lq.xyzw        mvp[2], 2(vi00)
     lq.xyzw        mvp[3], 3(vi00)
     lq.xyz         scale, 4(vi00)
     lq.xyz         offset, 5(vi00)
     lq.xyzw        gif_tag, 6(vi00)

     iaddiu         in_ptr, vi00, 7
     iaddiu         out_start, vi00, 100
     sq.xyzw        gif_tag, 0(out_start)
     iaddiu         out_ptr, out_start, 1
     iaddiu         count, vi00, 36

vert_loop:
     lq.xyzw        pos, 0(in_ptr)
     lq.xyzw        colour, 1(in_ptr)

     ; Transform to clip space and divide by w.
     mulax          acc, mvp[0], pos
     madday         acc, mvp[1], pos
     maddaz         acc, mvp[2], pos
     maddw          clip, mvp[3], pos
     div            q, vf00w, clipw
     mulq.xyz       ndc, clip, q

     ; Map to GS coordinates: x and y in 12.4 fixed point, z as an integer.
     ; ADC (bit 15 of w) is 0, so the GS draws every vertex.
     mul.xyz        screen, ndc, scale
     add.xyz        screen, screen, offset
     ftoi4.xy       gs_vert, screen
     ftoi0.z        gs_vert, screen
     sub.w          gs_vert, vf00, vf00

     sq.xyzw        colour, 0(out_ptr)
     sq.xyzw        gs_vert, 1(out_ptr)

     iaddiu         in_ptr, in_ptr, 2
     iaddiu         out_ptr, out_ptr, 2
     isubiu         count, count, 1
     ibne           count, vi00, vert_loop

     xgkick         out_start

     --exit
     --endexit

.END
