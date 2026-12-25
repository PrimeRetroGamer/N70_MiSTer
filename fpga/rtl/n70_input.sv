// SPDX-License-Identifier: GPL-3.0-or-later
// MiSTer input -> N70 key matrix. Bit row * 4 + col, the matrix ekeyp.dll scans (hps/ctl/keys.c
// g_keyrc).
//
// Gamepad: joystick_0 from hps_io, button order as CONF_STR's J line (N70.sv).
// Keyboard: PS/2 set 2 codes from hps_io: keypad digits, keypad * and keypad / for #, arrows, Enter ok, F1/F2 soft
// keys, F3 menu, F4 edit, F5 send, Esc end, Backspace c. Main keeps the keys that type (hps/main/support/n70).
module n70_input
(
	input             clk,
	input             reset,
	input             release_kb,           // lets go of every keyboard key
	input      [31:0] joy,
	input      [10:0] ps2_key,
	output     [27:0] keys
);

localparam [4:0] K_LSK = 0,  K_RSK = 1,  K_LEFT = 2, K_RIGHT = 3,
		   K_OK  = 4,  K_SEND = 5, K_UP = 6,   K_DOWN = 7,
		   K_7   = 8,  K_2 = 9,    K_3 = 10,   K_8 = 11,
		   K_5   = 12, K_1 = 14,   K_6 = 15,
		   K_9   = 16, K_STAR = 17, K_HASH = 19,
		   K_END = 20, K_4 = 23,
		   K_0   = 24, K_EDIT = 25, K_C = 26,  K_MENU = 27;

// joystick_0: 0 right, 1 left, 2 down, 3 up, then the J line: OK, Left soft, Right soft, Clear, Call, End,
// Menu, Edit, *, #, 1-9, 0.
wire [27:0] jk;
assign jk[K_RIGHT] = joy[0];
assign jk[K_LEFT]  = joy[1];
assign jk[K_DOWN]  = joy[2];
assign jk[K_UP]    = joy[3];
assign jk[K_OK]    = joy[4];
assign jk[K_LSK]   = joy[5];
assign jk[K_RSK]   = joy[6];
assign jk[K_C]     = joy[7];
assign jk[K_SEND]  = joy[8];
assign jk[K_END]   = joy[9];
assign jk[K_MENU]  = joy[10];
assign jk[K_EDIT]  = joy[11];
assign jk[K_STAR]  = joy[12];
assign jk[K_HASH]  = joy[13];
assign jk[K_1]     = joy[14];
assign jk[K_2]     = joy[15];
assign jk[K_3]     = joy[16];
assign jk[K_4]     = joy[17];
assign jk[K_5]     = joy[18];
assign jk[K_6]     = joy[19];
assign jk[K_7]     = joy[20];
assign jk[K_8]     = joy[21];
assign jk[K_9]     = joy[22];
assign jk[K_0]     = joy[23];
assign {jk[13], jk[18], jk[21], jk[22]} = 4'd0;

// keyboard: one held bit per matrix key; ps2_key[10] toggles on every event, [9] = pressed, [8] = E0 prefix. The
// keypad's Enter (kalt) has its own bit, so releasing one Enter while the other is held keeps the phone's OK down.
reg [27:0] kk;
reg        kenter;
reg        tog;
reg  [4:0] kbit;
reg        kvalid, kalt;
always @(*) begin
	kvalid = 1'b1;
	kalt   = 1'b0;
	kbit   = 5'd0;
	casez (ps2_key[8:0])
		9'h0_69:          kbit = K_1;
		9'h0_72:          kbit = K_2;
		9'h0_7A:          kbit = K_3;
		9'h0_6B:          kbit = K_4;
		9'h0_73:          kbit = K_5;
		9'h0_74:          kbit = K_6;
		9'h0_6C:          kbit = K_7;
		9'h0_75:          kbit = K_8;
		9'h0_7D:          kbit = K_9;
		9'h0_70:          kbit = K_0;
		9'h0_7C:          kbit = K_STAR;
		9'h1_4A:          kbit = K_HASH;
		9'h1_75:          kbit = K_UP;
		9'h1_72:          kbit = K_DOWN;
		9'h1_6B:          kbit = K_LEFT;
		9'h1_74:          kbit = K_RIGHT;
		9'h0_5A:          kbit = K_OK;
		9'h1_5A:          begin kbit = K_OK; kalt = 1'b1; end
		9'h0_05:          kbit = K_LSK;
		9'h0_06:          kbit = K_RSK;
		9'h0_04:          kbit = K_MENU;
		9'h0_0C:          kbit = K_EDIT;
		9'h0_03:          kbit = K_SEND;
		9'h0_76:          kbit = K_END;
		9'h0_66:          kbit = K_C;
		default:          kvalid = 1'b0;
	endcase
end

always @(posedge clk) begin
	tog <= ps2_key[10];
	if (reset | release_kb) begin
		kk     <= 28'd0;
		kenter <= 1'b0;
	end else if (tog != ps2_key[10] && kvalid) begin
		if (kalt)
			kenter <= ps2_key[9];
		else
			kk[kbit] <= ps2_key[9];
	end
end

assign keys = jk | kk | (28'(kenter) << K_OK);

endmodule
