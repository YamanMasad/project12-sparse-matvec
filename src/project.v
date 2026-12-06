`default_nettype none
module sparse_mac (
    input  wire signed [7:0]  weight,
    input  wire signed [7:0]  vector_element,
    input  wire signed [15:0] current_accumulator,

    output reg signed [15:0]  next_accumulator
);

    // An 8-bit signed value multiplied by another produces a 16-bit product.
    wire signed [15:0] product;

    // Extend both operands to 17 bits before adding.
    wire signed [16:0] accumulator_extended;
    wire signed [16:0] product_extended;
    wire signed [16:0] sum_extended;

    assign product = weight * vector_element;

    assign accumulator_extended = {
        current_accumulator[15], current_accumulator
    };

    assign product_extended = {
        product[15], product
    };

    assign sum_extended = accumulator_extended + product_extended;

    // Clamp the sum to the signed 16-bit range.
    always @(*) begin
        if (sum_extended > 17'sd32767)
            next_accumulator = 16'sd32767;
        else if (sum_extended < -17'sd32768)
            next_accumulator = -16'sd32768;
        else
            next_accumulator = sum_extended[15:0];
    end

endmodule
`default_nettype wire

// Copied unchanged from the existing experimental serial MAC.
module serial_mac_shared (
    input wire clk, input wire rst_n, input wire clear, input wire start,
    input wire signed [7:0] weight, input wire signed [7:0] vector_element,
    input wire signed [15:0] current_accumulator,
    output reg busy, output wire finish, output reg signed [15:0] result
);
    reg [7:0] remaining;
    reg [2:0] bit_index;
    reg signed [16:0] shifted, running_sum;
    wire subtract = (bit_index == 7) && remaining[0];
    wire [16:0] term = remaining[0] ? shifted : 17'd0;
    wire signed [16:0] next_sum = running_sum + (term ^ {17{subtract}}) + subtract;
    assign finish = busy && (bit_index == 7);
    always @* begin
        if (next_sum > 17'sd32767) result = 16'sd32767;
        else if (next_sum < -17'sd32768) result = -16'sd32768;
        else result = next_sum[15:0];
    end
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) busy <= 0;
        else if (clear) busy <= 0;
        else if (start && !busy) busy <= 1;
        else if (finish) busy <= 0;
    end
    // Work registers are loaded at start before they are consumed.
    always @(posedge clk) begin
        if (start && !busy) begin
            remaining <= weight;
            shifted <= {{9{vector_element[7]}},vector_element};
            running_sum <= {current_accumulator[15],current_accumulator};
            bit_index <= 0;
        end else if (busy) begin
            remaining <= remaining >> 1;
            shifted <= shifted <<< 1;
            running_sum <= next_sum;
            bit_index <= bit_index + 1'b1;
        end
    end
endmodule

`default_nettype none
// Area experiment: DEPTH-1 rotating slots and one ready/valid output register.
// The ring shifts every clock; the output register holds data through stalls.
module row_entry_fifo #(
 parameter integer WIDTH=12,
 parameter integer DEPTH=8,
 parameter integer PTR_WIDTH=(DEPTH<=2)?1:$clog2(DEPTH),
 parameter integer COUNT_WIDTH=$clog2(DEPTH+1)
)(
 input wire clk,rst_n,clear,
 input wire in_valid, output wire in_ready, input wire [WIDTH-1:0] in_data,
 output wire out_valid, input wire out_ready, output wire [WIDTH-1:0] out_data,
 output wire [COUNT_WIDTH-1:0] occupancy
);
 localparam integer RING_DEPTH=DEPTH-1;
 reg [PTR_WIDTH-1:0] head_pos,tail_pos;
 reg [COUNT_WIDTH-1:0] ring_count;
 reg hold_valid;
 reg [WIDTH-1:0] hold_data;
 wire [WIDTH-1:0] ring[0:RING_DEPTH-1];
 wire [COUNT_WIDTH-1:0] total_count=ring_count+hold_valid;
 wire push, transfer, pop;
 genvar g;
 assign in_ready=(total_count<DEPTH) && (ring_count<RING_DEPTH) && (tail_pos==0);
 assign out_valid=hold_valid;
 assign out_data=hold_valid ? hold_data : {WIDTH{1'b0}};
 assign occupancy=total_count;
 assign push=in_valid && in_ready;
 assign pop=hold_valid && out_ready;
 assign transfer=(ring_count!=0) && (head_pos==0) && (!hold_valid || out_ready);
 generate for(g=0;g<RING_DEPTH;g=g+1) begin:slot
  reg [WIDTH-1:0] data;
  if(g==RING_DEPTH-1) begin:last
   always @(posedge clk) data <= push ? in_data : ring[0];
  end else begin:other
   always @(posedge clk) data <= ring[g+1];
  end
  assign ring[g]=data;
 end endgenerate
 always @(posedge clk) if(transfer) hold_data<=ring[0];
 always @(posedge clk or negedge rst_n) begin
  if(!rst_n) begin head_pos<=0;tail_pos<=0;ring_count<=0;hold_valid<=0; end
  else if(clear) begin head_pos<=0;tail_pos<=0;ring_count<=0;hold_valid<=0; end
  else begin
   if(!transfer) begin if(head_pos==0) head_pos<=RING_DEPTH-1; else head_pos<=head_pos-1'b1; end
   if(!push) begin if(tail_pos==0) tail_pos<=RING_DEPTH-1; else tail_pos<=tail_pos-1'b1; end
   case({push,transfer})
    2'b10:ring_count<=ring_count+1'b1;
    2'b01:ring_count<=ring_count-1'b1;
    default:ring_count<=ring_count;
   endcase
   if(transfer) hold_valid<=1'b1;
   else if(pop) hold_valid<=1'b0;
  end
 end
endmodule
`default_nettype wire

`default_nettype none
// A single total-capacity FIFO feeds 1/2 independent row accumulators/MACs.
// Shared rotating vector bank; FIFO head may issue when its destination is free.
module matrix_engine #(
 parameter integer INDEX_W=3,DEPTH=8,LANES=1,MAC_SERIAL=1,
 parameter integer SKIP_ZERO_ACTIVATIONS=1,
 parameter integer LB=(LANES==2)?1:0, WIDTH=INDEX_W+9+LB,
 parameter integer CW=$clog2(DEPTH+1)
)(
 input wire clk,rst_n,clear,
 input wire vector_valid,input wire [2:0] vector_addr,output wire vector_ready,
 input wire signed [7:0] vector_data,
 input wire start,empty_row,start_lane,input wire [3:0] columns,
 input wire entry_valid,output wire entry_ready,
 input wire entry_lane,entry_last,input wire [INDEX_W-1:0] entry_column,
 input wire signed [7:0] entry_weight,
 input wire result_lane,output wire result_valid,input wire result_ready,
 output wire signed [15:0] result,output wire error,
 output wire [LANES-1:0] lane_busy
);
 reg signed [7:0] vectors[0:7];
 reg [2:0] position;
 always @(posedge clk or negedge rst_n) begin
  if(!rst_n) position<=0;
  else position<=position+1'b1;
 end
 assign vector_ready=position==vector_addr;
 genvar v;
 generate for(v=0;v<7;v=v+1) begin:shift
  always @(posedge clk) vectors[v]<=vectors[v+1];
 end endgenerate
 always @(posedge clk) vectors[7]<=vector_valid?vector_data:vectors[0];
 wire [WIDTH-1:0] head;
 wire [WIDTH-1:0] incoming;
 generate if(LANES==2) begin
  assign incoming={entry_lane,entry_last,entry_column,entry_weight};
 end else begin
  assign incoming={entry_last,entry_column,entry_weight};
 end endgenerate
 wire head_lane;
 generate if(LANES==2) begin
  assign head_lane=head[WIDTH-1];
 end else begin
  assign head_lane=0;
 end endgenerate
 wire last=head[INDEX_W+8];
 wire [INDEX_W-1:0] column=head[INDEX_W+7:8];
 wire signed [7:0] weight=head[7:0];
 // Exact zero contributes nothing, including after per-update saturation.
 wire skip_activation=SKIP_ZERO_ACTIVATIONS && (vectors[0]==8'sd0);
 wire coordinate_ok={1'b0,column}<(INDEX_W+1)'(columns);
 wire queue_valid,queue_ready;
 wire [CW-1:0] occupancy;
 wire [LANES-1:0] active,valid,errors;
 wire signed [15:0] results[0:LANES-1];
 wire pop=queue_valid && active[head_lane] && !lane_busy[head_lane] &&
          (!coordinate_ok || position==column[2:0]);
 assign entry_ready=queue_ready && active[entry_lane] && !clear;
 row_entry_fifo #(.WIDTH(WIDTH),.DEPTH(DEPTH)) fifo(.clk(clk),.rst_n(rst_n),.clear(clear),
  .in_valid(entry_valid && active[entry_lane] && !clear),.in_ready(queue_ready),
  .in_data(incoming),.out_valid(queue_valid),.out_ready(pop && !clear),
  .out_data(head),.occupancy(occupancy));
 assign result_valid=valid[result_lane];
 assign result=results[result_lane];
 assign error=|errors;
 genvar l;
 generate for(l=0;l<LANES;l=l+1) begin:lane
  reg signed [15:0] accumulator;
  reg working,available,failed,saved_last;
  wire start_this=start && start_lane==l;
  wire issue=pop && head_lane==l && !clear;
  wire finish;
  wire signed [15:0] next_accumulator;
  assign active[l]=working;
  assign valid[l]=available;
  assign errors[l]=failed;
  assign results[l]=accumulator;
  if(MAC_SERIAL) begin:serial
   serial_mac_shared mac(.clk(clk),.rst_n(rst_n),.clear(clear),
    .start(issue && coordinate_ok && !skip_activation),.weight(weight),.vector_element(vectors[0]),
    .current_accumulator(accumulator),.busy(lane_busy[l]),.finish(finish),
    .result(next_accumulator));
  end else begin:parallel
   assign lane_busy[l]=0;assign finish=0;
   sparse_mac mac(weight,vectors[0],accumulator,next_accumulator);
  end
  always @(posedge clk) if(issue && coordinate_ok && !skip_activation) saved_last<=last;
  always @(posedge clk or negedge rst_n) begin
   if(!rst_n) begin accumulator<=0;working<=0;available<=0;failed<=0;end
   else if(clear) begin accumulator<=0;working<=0;available<=0;failed<=0;end
   else begin
    if(result_ready && result_lane==l) available<=0;
    if(start_this) begin accumulator<=0;working<=!empty_row;available<=empty_row;failed<=0;end
    if(issue) begin
     if(coordinate_ok) begin if(!MAC_SERIAL && !skip_activation) accumulator<=next_accumulator;end
     else failed<=1;
     if(last && (!MAC_SERIAL || !coordinate_ok || skip_activation)) begin working<=0;available<=1;end
    end
    if(MAC_SERIAL && finish) begin
     accumulator<=next_accumulator;
     if(saved_last) begin working<=0;available<=1;end
    end
   end
  end
 end endgenerate
endmodule
`default_nettype wire

`timescale 1ns/1ps
`default_nettype none
// Experimental complete TT interface. See PROTOCOL.txt before using this top.
module tt_um_project12_row_stream #(
 parameter integer INDEX_W=3, FIFO_DEPTH=8, MAC_SERIAL=1,LANES=1,DENSE_ONLY=0
)(
 input wire [7:0] ui_in, output wire [7:0] uo_out,
 input wire [7:0] uio_in, output reg [7:0] uio_out,
 output wire [7:0] uio_oe, input wire ena,clk,rst_n
);
 // Asynchronous assertion, two-clock synchronized release.
 (* async_reg="true" *) reg [1:0] reset_release;
 always @(posedge clk or negedge rst_n) begin
  if(!rst_n) reset_release<=0;
  else reset_release<={reset_release[0],1'b1};
 end
 wire internal_rst_n=reset_release[1];
 localparam [2:0] IDLE=0,LOAD_X=1,HEADER=2,BEGIN_ROW=3,INPUT_ROW=4,WAIT_ROW=5,DONE=6;
 localparam [2:0] SAMPLE=0,CONFIG=1,START=2,VECTOR=3,MATRIX=4,RESULT=5,COUNTER=6,ACK=7;
 reg [2:0] state;
 wire [2:0] opcode=ui_in[7:5];
 wire valid=ui_in[0] && ena;
 reg [3:0] rows,cols;
 reg [6:0] estimate;
 reg [1:0] policy,config_position;
 reg config_complete,config_error,operation_error,mode_sparse;
 reg [3:0] sample_count,sample_nonzeros;
 reg sample_error;
 reg [15:0] sparse_operations,dense_operations;
 reg [2:0] vector_position,row_position;
 reg read_lane;
 wire write_lane=(LANES==2)?row_position[0]:1'b0;
 wire second_row=(LANES==2) && !row_position[0] && ({1'b0,row_position}+4'd1<rows);
 reg [6:0] budget,row_length,input_count;
 reg value_phase,result_high;
 reg [INDEX_W-1:0] saved_column;
 wire [7:0] total_elements=rows*cols;
 // Sparse row-count bytes are additional matrix metadata.
 wire estimate_sparse=({estimate,1'b0}+{4'b0,rows}) < total_elements;
 // Eight samples: implement 2*nz*C+8 < 8*C with a small threshold lookup.
 wire sampled_sparse=cols==1 ? 1'b0 : cols==2 ? sample_nonzeros<2 :
                     cols<=4 ? sample_nonzeros<3 : sample_nonzeros<4;
 wire chosen_sparse=!DENSE_ONLY && ((policy==3) || ((policy==0) && estimate_sparse) ||
                      ((policy==1) && sampled_sparse));
 wire config_ok=rows>=1 && rows<=8 && cols>=1 && cols<=8 &&
                {1'b0,estimate}<=total_elements &&
                !(!DENSE_ONLY && policy==1 && (sample_count!=8 || sample_error));
 wire start_ok=state==IDLE && config_complete && !config_error;
 wire engine_entry_ready,engine_vector_ready;
 wire engine_result_valid,engine_error;
 wire signed [15:0] engine_result;
 wire header_bad=uio_in>8'd64 || {1'b0,uio_in[6:0]}>{1'b0,budget};
 wire header_take=state==HEADER && opcode==MATRIX && valid;
 wire engine_start=(state==BEGIN_ROW) || (header_take && !header_bad);
 wire input_eligible=state==INPUT_ROW && opcode==MATRIX;
 wire matrix_ready=(state==HEADER) ||
   (state==INPUT_ROW && (!mode_sparse || value_phase ? engine_entry_ready : 1'b1));
 wire matrix_take=opcode==MATRIX && valid && matrix_ready;
 wire value_take=matrix_take && state==INPUT_ROW && (!mode_sparse || value_phase);
 wire result_selected=state==WAIT_ROW && engine_result_valid && opcode==RESULT;
 wire result_take=result_selected && valid && ui_in[4]==result_high;
 wire consume_result=result_take && result_high;
 wire vector_take=state==LOAD_X && opcode==VECTOR && valid && engine_vector_ready;
 wire signed [7:0] signed_host_data=uio_in;
 wire operation_start=opcode==START && valid && start_ok;
 wire counter_selected=opcode==COUNTER;
 reg ready;
 always @* begin
  ready=0;
  case(opcode)
   SAMPLE,CONFIG:ready=state==IDLE;
   START:ready=start_ok;
   VECTOR:ready=state==LOAD_X && engine_vector_ready;
   MATRIX:ready=matrix_ready;
   RESULT:ready=result_selected && ui_in[4]==result_high;
   COUNTER:ready=1;
   ACK:ready=state==DONE;
  endcase
 end
 wire [LANES-1:0] lane_busy;
 matrix_engine #(.INDEX_W(INDEX_W),.DEPTH(FIFO_DEPTH),.MAC_SERIAL(MAC_SERIAL),.LANES(LANES)) engine(
  .clk(clk),.rst_n(internal_rst_n),.clear(operation_start),
  .vector_valid(vector_take),.vector_addr(vector_position),.vector_ready(engine_vector_ready),
  .vector_data(signed_host_data),
  .start(engine_start),.empty_row(state==HEADER && uio_in==0),.start_lane(write_lane),.columns(cols),
  .entry_valid(input_eligible && valid && (!mode_sparse || value_phase)),
  .entry_ready(engine_entry_ready),
  .entry_lane(write_lane),
  .entry_column(mode_sparse?saved_column:INDEX_W'(input_count)),
  .entry_last(input_count+1'b1==row_length),
  .entry_weight(signed_host_data),.result_valid(engine_result_valid),
  .result_lane(read_lane),.result_ready(consume_result),.result(engine_result),.error(engine_error),.lane_busy(lane_busy)
 );
 always @* begin
  uio_out=0;
  if(ena && internal_rst_n && result_selected) uio_out=ui_in[4]?engine_result[15:8]:engine_result[7:0];
  else if(ena && internal_rst_n && counter_selected) begin
   case(ui_in[2:1])
    0:uio_out=sparse_operations[7:0];
    1:uio_out=sparse_operations[15:8];
    2:uio_out=dense_operations[7:0];
    3:uio_out=dense_operations[15:8];
   endcase
  end
 end
 assign uio_oe=ena && internal_rst_n && (result_selected || counter_selected)?8'hff:8'h00;
 assign uo_out=ena && internal_rst_n ? {sample_error,engine_result_valid && state==WAIT_ROW,
                     config_complete,mode_sparse,
                     (operation_error || config_error || sample_error),
                     state==DONE,(state!=IDLE && state!=DONE),ready} : 8'd0;
 always @(posedge clk or negedge internal_rst_n) begin
  if(!internal_rst_n) begin
   state<=IDLE;rows<=0;cols<=0;estimate<=0;policy<=0;config_position<=0;
   config_complete<=0;config_error<=0;operation_error<=0;mode_sparse<=0;
   sample_count<=0;sample_nonzeros<=0;sample_error<=0;read_lane<=0;
   sparse_operations<=0;dense_operations<=0;
   vector_position<=0;row_position<=0;budget<=0;row_length<=0;input_count<=0;
   value_phase<=0;result_high<=0;saved_column<=0;
  end else begin
   if(!DENSE_ONLY && state==IDLE && opcode==SAMPLE && valid) begin
    if(ui_in[1]) begin sample_count<=0;sample_nonzeros<=0;sample_error<=0;end
    else if(sample_count<8) begin
     sample_count<=sample_count+1'b1;
     if(uio_in!=0) sample_nonzeros<=sample_nonzeros+1'b1;
    end else sample_error<=1;
   end
   if(state==IDLE && opcode==CONFIG && valid) begin
    case(config_position)
     0:begin rows<=uio_in[3:0];config_complete<=0;config_error<=|uio_in[7:4];end
     1:begin cols<=uio_in[3:0];config_error<=config_error || (|uio_in[7:4]);end
     2:begin estimate<=uio_in[6:0];config_error<=config_error || uio_in[7];end
     3:begin policy<=uio_in[1:0];config_error<=config_error || (|uio_in[7:2]);config_complete<=1;end
    endcase
    config_position<=config_position+1'b1;
   end
   case(state)
    IDLE:if(operation_start) begin
     mode_sparse<=chosen_sparse;operation_error<=!config_ok;
     vector_position<=0;row_position<=0;budget<=64;result_high<=0;value_phase<=0;read_lane<=0;
     if(config_ok) begin
      state<=LOAD_X;
      if(chosen_sparse) sparse_operations<=sparse_operations+1'b1;
      else dense_operations<=dense_operations+1'b1;
     end else state<=DONE;
    end
    LOAD_X:if(vector_take) begin
     vector_position<=vector_position+1'b1;
     if({1'b0,vector_position}+4'd1==cols) state<=mode_sparse?HEADER:BEGIN_ROW;
    end
    HEADER:if(header_take) begin
     result_high<=0;value_phase<=0;input_count<=0;row_length<=uio_in[6:0];
     if(header_bad) begin operation_error<=1;state<=DONE;end
     else begin
      budget<=budget-uio_in[6:0];
      if(uio_in==0 && second_row) begin row_position<=row_position+1'b1;state<=HEADER;end
      else state<=uio_in==0?WAIT_ROW:INPUT_ROW;
     end
    end
    BEGIN_ROW:if(engine_start) begin
     result_high<=0;input_count<=0;value_phase<=0;
     row_length<={3'b0,cols};state<=INPUT_ROW;
    end
    INPUT_ROW:if(matrix_take) begin
     if(mode_sparse && !value_phase) begin
      saved_column<=uio_in[INDEX_W-1:0];value_phase<=1;
      if(|(uio_in >> INDEX_W)) operation_error<=1;
     end else begin
      value_phase<=0;input_count<=input_count+1'b1;
      if(input_count+1'b1==row_length) begin
       if(second_row) begin row_position<=row_position+1'b1;state<=mode_sparse?HEADER:BEGIN_ROW;end
       else state<=WAIT_ROW;
      end
     end
    end
    WAIT_ROW:begin
     if(engine_result_valid && engine_error) operation_error<=1;
     if(result_take && !result_high) result_high<=1;
     if(consume_result) begin
      result_high<=0;
      if(LANES==2 && row_position[0] && !read_lane) read_lane<=1;
      else begin
       read_lane<=0;row_position<=row_position+1'b1;
       if({1'b0,row_position}+4'd1==rows) state<=DONE;
       else state<=mode_sparse?HEADER:BEGIN_ROW;
      end
     end
    end
    DONE:if(opcode==ACK && valid) state<=IDLE;
    default:state<=IDLE;
   endcase
  end
 end
endmodule
`default_nettype wire
