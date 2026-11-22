/*
 * Copyright (c) 2026 LuisAngelFierro
 * SPDX-License-Identifier: Apache-2.0
 *
 * Robot que aprende a navegar (robot that learns to navigate).
 *
 * A robot lives in a 4x4 grid with walls and a goal. It learns, by trial and
 * error, the value of every cell (value-based reinforcement learning,
 * Real-Time Dynamic Programming) and shows its "mind" live on a VGA monitor:
 * a heat map of the learned values, the robot, the goal, the walls and a bar
 * with the length of the last episode (it gets shorter as the robot learns).
 *
 * ui_in[3:0]  goal cell (0..15, row * 4 + col)
 * ui_in[5:4]  obstacle map (0 empty, 1 block, 2 wall with door, 3 zigzag)
 * ui_in[7:6]  speed: 0 = 1 step / 8 frames, 1 = 1 step / frame,
 *                    2 = 1 step / 8 lines, 3 = 1 step / line (turbo)
 * uo_out      TinyVGA PMOD (R1 G1 B1 VS R0 G0 B0 HS), 640x480 @ 60 Hz
 * uio_out[3:0] last move, one-hot (N, S, E, W) for an external robot
 * uio_out[4]  toggles on every step
 * uio_out[5]  toggles every time the goal is reached
 * uio_out[6]  1 if the last move was a random exploration move
 */

`default_nettype none

module tt_um_luisangelfierro_robot_rl (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock (25.175 MHz for VGA)
    input  wire       rst_n     // reset_n - low to reset
);

  // ------------------------------------------------------------------ VGA timing
  wire [9:0] hpos;
  wire [9:0] vpos;
  wire       hsync;
  wire       vsync;
  wire       display_on;

  rr_hvsync vga (
      .clk       (clk),
      .rst_n     (rst_n),
      .hpos      (hpos),
      .vpos      (vpos),
      .hsync     (hsync),
      .vsync     (vsync),
      .display_on(display_on)
  );

  // ------------------------------------------------------------------ step trigger
  // Steps always start at the beginning of the horizontal blanking (h = 640),
  // so the learning core never competes with the picture for its read port.
  wire       at_hblank  = (hpos == 10'd640);
  wire       frame_tick = at_hblank && (vpos == 10'd480);
  reg  [2:0] frame_cnt;
  reg        trigger;

  always @(*) begin
    case (ui_in[7:6])
      2'd0:    trigger = frame_tick && (frame_cnt == 3'd0);
      2'd1:    trigger = frame_tick;
      2'd2:    trigger = at_hblank && (vpos[2:0] == 3'd0);
      default: trigger = at_hblank;
    endcase
  end

  always @(posedge clk) begin
    if (!rst_n) frame_cnt <= 3'd0;
    else if (frame_tick) frame_cnt <= frame_cnt + 3'd1;
  end

  // ------------------------------------------------------------------ learning core
  wire [3:0]  pix_cell;
  wire [4:0]  pix_val;
  wire [3:0]  robot;
  wire [3:0]  goal;
  wire [15:0] walls;
  wire [5:0]  last_len;
  wire [1:0]  last_act;
  wire        step_tgl;
  wire        goal_tgl;
  wire        explored;

  rr_core core (
      .clk     (clk),
      .rst_n   (rst_n),
      .trigger (trigger),
      .cfg_in  (ui_in[5:0]),
      .pix_idx (pix_cell),
      .pix_val (pix_val),
      .robot   (robot),
      .goal    (goal),
      .walls   (walls),
      .last_len(last_len),
      .last_act(last_act),
      .step_tgl(step_tgl),
      .goal_tgl(goal_tgl),
      .explored(explored)
  );

  // ------------------------------------------------------------------ picture
  wire [1:0] red;
  wire [1:0] green;
  wire [1:0] blue;

  rr_render render (
      .h         (hpos),
      .v         (vpos),
      .display_on(display_on),
      .val       (pix_val),
      .robot     (robot),
      .goal      (goal),
      .walls     (walls),
      .last_len  (last_len),
      .explored  (explored),
      .cell      (pix_cell),
      .r         (red),
      .g         (green),
      .b         (blue)
  );

  // Registered outputs keep the VGA signals clean; colour and sync stay aligned.
  reg [7:0] uo_reg;
  always @(posedge clk) begin
    if (!rst_n) uo_reg <= 8'b1000_1000;  // both syncs inactive (high)
    else uo_reg <= {hsync, blue[0], green[0], red[0], vsync, blue[1], green[1], red[1]};
  end
  assign uo_out = uo_reg;

  wire [3:0] dir_onehot = 4'b0001 << last_act;
  assign uio_out = {1'b0, explored, goal_tgl, step_tgl, dir_onehot};
  assign uio_oe  = 8'hFF;

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, uio_in, 1'b0};

endmodule

// ============================================================================
// 640x480 @ 60 Hz VGA timing (25.175 MHz pixel clock)
// ============================================================================
module rr_hvsync (
    input  wire       clk,
    input  wire       rst_n,
    output reg  [9:0] hpos,
    output reg  [9:0] vpos,
    output wire       hsync,
    output wire       vsync,
    output wire       display_on
);
  always @(posedge clk) begin
    if (!rst_n) begin
      hpos <= 10'd0;
      vpos <= 10'd0;
    end else if (hpos == 10'd799) begin
      hpos <= 10'd0;
      vpos <= (vpos == 10'd524) ? 10'd0 : vpos + 10'd1;
    end else begin
      hpos <= hpos + 10'd1;
    end
  end

  assign hsync      = ~((hpos >= 10'd656) && (hpos < 10'd752));
  assign vsync      = ~((vpos >= 10'd490) && (vpos < 10'd492));
  assign display_on = (hpos < 10'd640) && (vpos < 10'd480);
endmodule

// ============================================================================
// Learning core: grid world, value table, decisions and exploration
// ============================================================================
module rr_core (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        trigger,
    input  wire [5:0]  cfg_in,    // {map[1:0], goal[3:0]}
    input  wire [3:0]  pix_idx,   // cell the renderer wants to read
    output wire [4:0]  pix_val,   // value of that cell
    output reg  [3:0]  robot,
    output wire [3:0]  goal,
    output wire [15:0] walls,
    output reg  [5:0]  last_len,
    output reg  [1:0]  last_act,
    output reg         step_tgl,
    output reg         goal_tgl,
    output reg         explored
);
  localparam [1:0] S_IDLE = 2'd0, S_EVAL = 2'd1, S_DECIDE = 2'd2, S_RESP = 2'd3;
  localparam [4:0] GOAL_REWARD = 5'd31;
  localparam [5:0] MAX_STEPS = 6'd63;

  reg [79:0] vtab;          // 16 cells x 5-bit learned value
  reg [5:0]  cfg;
  reg        need_respawn;
  reg [1:0]  state;
  reg [1:0]  a_idx;
  reg [4:0]  best_q;
  reg [1:0]  best_a;
  reg [5:0]  steps;
  reg [15:0] lfsr;
  reg [3:0]  resp_c;
  reg [3:0]  resp_k;

  assign goal = cfg[3:0];

  reg [15:0] map_mask;
  always @(*) begin
    case (cfg[5:4])
      2'd0:    map_mask = 16'h0000;  // empty field
      2'd1:    map_mask = 16'h0660;  // 2x2 block in the middle
      2'd2:    map_mask = 16'h0700;  // wall with a door on the right
      default: map_mask = 16'hE070;  // zigzag
    endcase
  end
  assign walls = map_mask & ~(16'h0001 << goal);

  // Cell reached from s with action a (stays in place if it hits a wall or the border)
  function [3:0] next_cell;
    input [3:0]  s;
    input [1:0]  a;
    input [15:0] w;
    reg   [3:0]  t;
    reg          ok;
    begin
      case (a)
        2'd0: begin ok = (s[3:2] != 2'd0); t = s - 4'd4; end  // N
        2'd1: begin ok = (s[3:2] != 2'd3); t = s + 4'd4; end  // S
        2'd2: begin ok = (s[1:0] != 2'd3); t = s + 4'd1; end  // E
        default: begin ok = (s[1:0] != 2'd0); t = s - 4'd1; end  // W
      endcase
      next_cell = (ok && !w[t]) ? t : s;
    end
  endfunction

  // Discount factor 7/8: v - v/8
  function [4:0] gamma;
    input [4:0] v;
    begin
      gamma = v - {3'b000, v[4:3]};
    end
  endfunction

  wire [15:0] lfsr_next = {lfsr[14:0], lfsr[15] ^ lfsr[14] ^ lfsr[12] ^ lfsr[3]};

  // One shared read port: the learning core uses it only during horizontal blanking
  wire        busy     = (state != S_IDLE);
  wire [3:0]  eval_sp  = next_cell(robot, a_idx, walls);
  wire [3:0]  rd_idx   = busy ? eval_sp : pix_idx;
  reg  [4:0]  rd_val;
  always @(*) begin
    case (rd_idx)
      4'd0:    rd_val = vtab[4:0];
      4'd1:    rd_val = vtab[9:5];
      4'd2:    rd_val = vtab[14:10];
      4'd3:    rd_val = vtab[19:15];
      4'd4:    rd_val = vtab[24:20];
      4'd5:    rd_val = vtab[29:25];
      4'd6:    rd_val = vtab[34:30];
      4'd7:    rd_val = vtab[39:35];
      4'd8:    rd_val = vtab[44:40];
      4'd9:    rd_val = vtab[49:45];
      4'd10:   rd_val = vtab[54:50];
      4'd11:   rd_val = vtab[59:55];
      4'd12:   rd_val = vtab[64:60];
      4'd13:   rd_val = vtab[69:65];
      4'd14:   rd_val = vtab[74:70];
      default: rd_val = vtab[79:75];
    endcase
  end
  assign pix_val = rd_val;

  wire [4:0]  eval_q   = (eval_sp == goal) ? GOAL_REWARD : gamma(rd_val);

  wire        explore  = (lfsr[6:4] == 3'd0);
  wire [1:0]  act      = explore ? lfsr[8:7] : best_a;
  wire [3:0]  act_sp   = next_cell(robot, act, walls);
  wire [5:0]  steps_nx = steps + 6'd1;
  wire        resp_bad = walls[resp_c] || (resp_c == goal);

  integer i;
  always @(posedge clk) begin
    if (!rst_n) begin
      vtab         <= 80'd0;
      cfg          <= 6'd0;
      need_respawn <= 1'b1;
      state        <= S_IDLE;
      a_idx        <= 2'd0;
      best_q       <= 5'd0;
      best_a       <= 2'd0;
      steps        <= 6'd0;
      last_len     <= 6'd0;
      lfsr         <= 16'hACE1;
      resp_c       <= 4'd0;
      resp_k       <= 4'd0;
      robot        <= 4'd0;
      last_act     <= 2'd0;
      step_tgl     <= 1'b0;
      goal_tgl     <= 1'b0;
      explored     <= 1'b0;
    end else begin
      case (state)
        S_IDLE: begin
          if (trigger) begin
            if (need_respawn || (cfg_in != cfg)) begin
              if (cfg_in != cfg) begin
                vtab <= 80'd0;     // new goal or map: forget everything
                cfg  <= cfg_in;
              end
              need_respawn <= 1'b0;
              resp_c       <= lfsr[3:0];
              resp_k       <= 4'd0;
              state        <= S_RESP;
            end else begin
              a_idx <= 2'd0;
              state <= S_EVAL;
            end
          end
        end

        S_EVAL: begin  // look one step ahead in direction a_idx
          if ((a_idx == 2'd0) || (eval_q > best_q) || ((eval_q == best_q) && lfsr[a_idx])) begin
            best_q <= eval_q;
            best_a <= a_idx;
          end
          if (a_idx == 2'd3) state <= S_DECIDE;
          a_idx <= a_idx + 2'd1;
        end

        S_DECIDE: begin  // learn, then move (exploring 1 time in 8)
          for (i = 0; i < 16; i = i + 1)
            if (robot == i[3:0]) vtab[i*5 +: 5] <= best_q;
          lfsr     <= lfsr_next;
          last_act <= act;
          step_tgl <= ~step_tgl;
          explored <= explore;
          robot    <= act_sp;
          if (act_sp == goal) begin
            last_len <= steps_nx;
            goal_tgl <= ~goal_tgl;
            resp_c   <= lfsr_next[3:0];
            resp_k   <= 4'd0;
            state    <= S_RESP;
          end else if (steps_nx == MAX_STEPS) begin
            last_len <= MAX_STEPS;
            resp_c   <= lfsr_next[3:0];
            resp_k   <= 4'd0;
            state    <= S_RESP;
          end else begin
            steps <= steps_nx;
            state <= S_IDLE;
          end
        end

        default: begin  // S_RESP: place the robot on a random free cell
          if (resp_bad && (resp_k != 4'd15)) begin
            resp_c <= resp_c + 4'd1;
            resp_k <= resp_k + 4'd1;
          end else begin
            robot <= resp_c;
            steps <= 6'd0;
            lfsr  <= lfsr_next;
            state <= S_IDLE;
          end
        end
      endcase
    end
  end
endmodule

// ============================================================================
// Renderer: board 4x4 cells of 96x96 pixels at (128, 24), status bar below
// ============================================================================
module rr_render (
    input  wire [9:0]  h,
    input  wire [9:0]  v,
    input  wire        display_on,
    input  wire [4:0]  val,
    input  wire [3:0]  robot,
    input  wire [3:0]  goal,
    input  wire [15:0] walls,
    input  wire [5:0]  last_len,
    input  wire        explored,
    output wire [3:0]  cell,
    output reg  [1:0]  r,
    output reg  [1:0]  g,
    output reg  [1:0]  b
);
  wire [1:0] col = (h < 10'd224) ? 2'd0 : (h < 10'd320) ? 2'd1 : (h < 10'd416) ? 2'd2 : 2'd3;
  wire [1:0] row = (v < 10'd120) ? 2'd0 : (v < 10'd216) ? 2'd1 : (v < 10'd312) ? 2'd2 : 2'd3;
  wire [9:0] col_x = (col == 2'd0) ? 10'd128 : (col == 2'd1) ? 10'd224 : (col == 2'd2) ? 10'd320 : 10'd416;
  wire [9:0] row_y = (row == 2'd0) ? 10'd24 : (row == 2'd1) ? 10'd120 : (row == 2'd2) ? 10'd216 : 10'd312;
  wire [9:0] lx = h - col_x;
  wire [9:0] ly = v - row_y;
  assign cell = {row, col};

  wire in_board  = (h >= 10'd128) && (h < 10'd512) && (v >= 10'd24) && (v < 10'd408);
  wire grid      = (lx < 10'd2) || (ly < 10'd2) || (h >= 10'd510) || (v >= 10'd406);
  wire robot_px  = (cell == robot) && (lx >= 10'd30) && (lx < 10'd66) && (ly >= 10'd30) && (ly < 10'd66);
  wire is_goal   = (cell == goal);
  wire inner     = (lx >= 10'd28) && (lx < 10'd68) && (ly >= 10'd28) && (ly < 10'd68);
  wire ring      = (lx >= 10'd16) && (lx < 10'd80) && (ly >= 10'd16) && (ly < 10'd80) && !inner;
  wire is_wall   = walls[cell];
  wire in_bar    = (v >= 10'd424) && (v < 10'd448) && (h >= 10'd64) && (h < 10'd568);
  wire [9:0] bar_x   = h - 10'd64;
  wire [9:0] bar_len = {1'b0, last_len, 3'b000};
  wire bar_fill  = (bar_x < bar_len);

  always @(*) begin
    {r, g, b} = 6'b00_00_00;
    if (display_on) begin
      if (in_board) begin
        if (grid)                {r, g, b} = 6'b01_01_01;
        else if (robot_px)       {r, g, b} = explored ? 6'b11_00_11 : 6'b11_11_11;
        else if (is_goal)        {r, g, b} = ring ? 6'b11_11_00 : 6'b00_11_00;
        else if (is_wall)        {r, g, b} = 6'b10_01_00;
        else if (val == 5'd0)    {r, g, b} = 6'b00_00_01;
        else if (val < 5'd8)     {r, g, b} = 6'b00_01_01;
        else if (val < 5'd16)    {r, g, b} = 6'b00_01_10;
        else if (val < 5'd24)    {r, g, b} = 6'b00_10_11;
        else                     {r, g, b} = 6'b01_11_11;
      end else if (in_bar) begin
        {r, g, b} = bar_fill ? 6'b11_01_00 : 6'b01_01_01;
      end
    end
  end
endmodule
