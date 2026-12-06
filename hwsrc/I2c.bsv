package I2c;

import FIFOF::*;
import ConfigReg::*;
import RegIf::*;
import I2cRegs::*;

function Reg#(t) roReg(t init) = interface Reg;
  method t _read = init;
  method Action _write(t _) = noAction;
endinterface;

// 本包不认识任何总线：对外只给中立的 RegIf，接哪种总线由 wrap 或装配决定。
typedef struct {
  Bool slave;
  Bool timeout;
  Bool dmaReq;
} I2cCfg;

// I2C 是开漏线：只往下拉，放手就让上拉电阻把线拉高。所以对外给的是
// 「拉不拉」而不是「输出什么」——把它当推挽驱动接会烧驱动器。
interface I2cPins;
  (* always_ready, result = "scl_pull" *) method Bit#(1) scl_pull;
  (* always_ready, result = "sda_pull" *) method Bit#(1) sda_pull;
  (* always_ready, always_enabled, prefix = "" *)
  method Action scl_in((* port = "scl_i" *) Bit#(1) v);
  (* always_ready, always_enabled, prefix = "" *)
  method Action sda_in((* port = "sda_i" *) Bit#(1) v);
endinterface

interface I2cDmaPins;
  (* always_ready, result = "dma_tx_req" *) method Bit#(1) tx_req;
  (* always_ready, result = "dma_rx_req" *) method Bit#(1) rx_req;
endinterface

interface I2cIfc#(numeric type aw, numeric type dw, numeric type fifoDepth);
  interface RegIf#(aw, dw) regs;
  interface I2cPins        pins;
  interface I2cDmaPins     dma;
  (* always_ready *) method Bool irq;
endinterface

typedef enum { Idle, Start, Bit0, Ack, Stop } Phase deriving (Bits, Eq, FShow);

// 一个位切五份，每份 presc + 1 拍（OpenCores 规范 3.2.1：the core uses a 5*SCL clock
// internally，prescale = clk / (5·SCL) − 1）。原来切四份，软件照这个公式算出的 100 kHz
// 实际跑成 125 kHz；而且四份里 SCL 低、高各两份，表 10 的 tLOW（快速模式 0.52 个位）
// 与 tSU;STO（标准模式 0.40 个位）都凑不够。各相的份数：
//   数据位与应答位 5：0～2 拉低 SCL（第 0 份开头换数据），3～4 放开，第 3 份末尾采样
//   起始 8：0～2 重复起始时拉低 SCL、放开 SDA，3～5 两线都高（tSU;STA 0.6），6～7 拉低 SDA（tHD;STA 0.4）
//   停止 6：0～2 拉低两线（tLOW 0.6），3～4 放开 SCL（tSU;STO 0.4），5 放开 SDA
function Bit#(3) lastSlice(Phase p);
  case (p)
    Start:   return 7;
    Stop:    return 5;
    default: return 4;
  endcase
endfunction

module mkI2c#(I2cCfg cfg)(I2cIfc#(aw, dw, fifoDepth))
    provisos (Mul#(TDiv#(dw, 8), 8, dw), Add#(_a, 8, aw), Add#(_b, 16, dw),
              Add#(_c, 1, dw), Add#(_d, 8, dw), Add#(_e, 7, dw), Add#(_f, 32, dw));

  I2cRegsIfc#(aw, dw, fifoDepth) r <- mkI2cRegs(
      I2cRegsCfg { slave: cfg.slave, timeout: cfg.timeout });

  // 寄存器图说的是「写即压入、读即弹出」，那就得真有队列。原来 txdata 被
  // 直接读、rxdata 直接publish 移位寄存器，fifoDepth 这个参数从 1 到 8
  // 面积一动不动——价目表早就在说它什么也没改变。
  //
  // 两个队列都取无门控：first/deq 一旦带隐式条件，就会被提到整条规则头上，
  // 而 accept 只在写方向才需要数据。守卫由规则自己写明。
  FIFOF#(Bit#(8)) txq <- mkGSizedFIFOF(True, True, valueOf(fifoDepth));
  FIFOF#(Bit#(8)) rxq <- mkGSizedFIFOF(True, True, valueOf(fifoDepth));

  Reg#(Phase)     ph    <- mkConfigReg(Idle);
  Reg#(Bit#(16))  div   <- mkReg(0);
  Reg#(Bit#(3))   slice <- mkReg(0);
  Reg#(Bit#(4))   bitn  <- mkReg(0);
  Reg#(Bit#(8))   sh    <- mkReg(0);
  Reg#(Bit#(1))   ackIn <- mkReg(1);
  Reg#(Bool)      rdDir <- mkReg(False);
  Reg#(Bool)      doStop <- mkReg(False);
  Reg#(Bool)      irqf  <- mkReg(False);
  // 总线归不归自己：从自己发出起始，到自己的停止或输掉仲裁。「总线还忙就把
  // SCL 留在低位」看的是这一位。状态寄存器的 BUSY 看的是线（lineBusy）：
  // 规范说起始之后总线就忙、直到停止，不管是谁发的。它与「正在传一个字节」
  // 的 TIP 是两件事，原来两位驱动的是同一个表达式
  Reg#(Bool)      own   <- mkReg(False);
  // 这一次起始是不是重复起始。受理那一拍 own 也在被置上，起始相里再看 own
  // 分不出来，所以当场锁下
  Reg#(Bool)      rep   <- mkReg(False);
  // 3.1.8：仲裁输了。下一条起始命令清掉，与 OpenCores 的 AL 同义
  Reg#(Bool)      al    <- mkReg(False);

  Wire#(Bit#(1)) sclIn <- mkBypassWire;
  Wire#(Bit#(1)) sdaIn <- mkBypassWire;

  // 线上的起始与停止，不管是谁发的
  Reg#(Bit#(1))   sclWas   <- mkReg(1);
  Reg#(Bit#(1))   sdaWas   <- mkReg(1);
  Reg#(Bool)      lineBusy <- mkReg(False);

  Reg#(Bool) doAck   <- mkReg(False);
  // 命令要粘住：写方向取不到数就得等，而脉冲只有一拍，等一拍就丢了。
  // 口 0 归 accept 消费、口 1 归 mark 置位——消费必须排在置位之前，
  // 反过来会让「总线 -> mark -> accept -> 总线」成环（G0095）。
  Reg#(Bool) cmdRdy[2] <- mkCReg(2, False);
  Reg#(Bool) cmdDly  <- mkReg(False);
  Reg#(Bool) txPend  <- mkReg(False);

  Reg#(Bool) swIrq   <- mkReg(False);
  Wire#(Bool) irqSetW <- mkDWire(False);
  Wire#(Bool) irqClrW <- mkDWire(False);

  rule track_sw_irq;
    if (irqClrW) swIrq <= False;
    else if (irqSetW) swIrq <= True;
  endrule

  Reg#(Bit#(16)) stretchCnt = roReg(0);
  Reg#(Bool)     timedOut   = roReg(False);
  Reg#(Bit#(5))  recCnt     = roReg(0);
  Reg#(Bit#(16)) recDiv     = roReg(0);
  Reg#(Bool)     recPend[2]     <- mkCReg(2, False);
  Reg#(Bool)     toutClrPend[2] <- mkCReg(2, False);
  Wire#(Bool)    recoverW   <- mkDWire(False);
  Wire#(Bool)    toutClrW   <- mkDWire(False);
  PulseWire      toutHitPw  <- mkPulseWire;

  if (cfg.timeout) begin
    stretchCnt <- mkReg(0);
    timedOut   <- mkReg(False);
    recCnt     <- mkReg(0);
    recDiv     <- mkReg(0);

    rule mark_tout;
      if (recoverW) recPend[1] <= True;
      if (toutClrW) toutClrPend[1] <= True;
    endrule

    rule step_tout;
      if (toutHitPw) timedOut <= True;
      else if (toutClrPend[0]) begin
        timedOut <= False;
        toutClrPend[0] <= False;
      end
      if (ph == Idle && recPend[0] && recCnt == 0) begin
        recCnt <= 18;
        recDiv <= r.presc;
        recPend[0] <= False;
      end else if (recCnt != 0) begin
        if (recDiv != 0) recDiv <= recDiv - 1;
        else begin
          recDiv <= r.presc;
          recCnt <= recCnt - 1;
        end
      end
    endrule
  end

  // 一个寄存器里所有字段的 swmod 脉冲是同一个信号：它说的是「CMD 被写过」，
  // 不是「这一位被置上了」。位的新值要下一拍才落进寄存器，所以先记下写过，
  // 下一拍再看位。把脉冲当位用的话，任何一次写 CMD 都会走起始那一支，
  // wr / rd / stop / ack 四个位全都不起作用。
  rule mark;
    cmdDly <= r.cmd_start_wr;
    if (cmdDly) cmdRdy[1] <= True;
    txPend <= r.txdata_data_wr;
  endrule

  // 压数单列一条规则。写在别处的分支里，队列的隐式条件会被提到整条规则头上。
  rule pushTx (txPend && txq.notFull);
    txq.enq(r.txdata_data);
  endrule

  // 软件读过 rxdata 就弹一个
  rule popRx (r.rxdata_data_rd && rxq.notEmpty);
    rxq.deq;
  endrule

  rule watch;
    sclWas <= sclIn;
    sdaWas <= sdaIn;
    Bool high = sclIn == 1 && sclWas == 1;
    if (high && sdaWas == 1 && sdaIn == 0)
      lineBusy <= True;
    else if (high && sdaWas == 0 && sdaIn == 1)
      lineBusy <= False;
  endrule

  // 起始与写方向都要一个字节，读方向不要
  Bool needsData = r.cmd_start == 1 || r.cmd_wr == 1;
  // 这一次写 cmd 到底有没有下命令。命令寄存器的 swmod 脉冲是**寄存器级**的，
  // 说的只是「cmd 被写过」——不问这一句，一次纯粹的中断应答会白发九个时钟
  // 加一个 0xFF 的字节到总线上。
  Bool anyCmd = r.cmd_start == 1 || r.cmd_wr == 1
                || r.cmd_rd == 1 || r.cmd_stop == 1;

  // 3.1.8：总线空闲才许起始。别的主控停止之后，起始相前六份 SDA 都是高的，
  // tBUF 天然超过一个位，不必另外再等
  rule accept (ph == Idle && r.ctrl_en == 1 && cmdRdy[0]
               && (!needsData || txq.notEmpty)
               && (r.cmd_start == 0 || own || !lineBusy));
    cmdRdy[0] <= False;
    if (cfg.timeout) stretchCnt <= 0;
    if (!anyCmd) begin
      // 只写了应答位：清标志，别的什么也不做
      if (r.cmd_iack == 1) irqf <= False;
    end else begin
      if (needsData) txq.deq;
      // 读的时候放手让从机驱动
      sh <= needsData ? txq.first : 8'hFF;
      slice <= 0;
      div   <= r.presc;
      irqf  <= False;
      if (r.cmd_start == 1) begin
        ph     <= Start;
        rep    <= own;
        own    <= True;
        al     <= False;
        rdDir  <= False;
        doStop <= False;
        doAck  <= False;
      end else if (r.cmd_stop == 1 && r.cmd_wr == 0 && r.cmd_rd == 0) begin
        // 只下停止：就发一个停止条件。原来这一支也走位相，于是白发一个字节
        // 加一个应答位，线上多出九个时钟。
        ph     <= Stop;
        doStop <= True;
      end else begin
        ph     <= Bit0;
        bitn   <= 0;
        rdDir  <= r.cmd_rd == 1;
        doStop <= r.cmd_stop == 1;
        doAck  <= r.cmd_ack == 1;
      end
    end
  endrule

  // 这一份里自己放开了 SCL
  Bool sclFree = case (ph)
                   Start: return !(rep && slice < 3);
                   Bit0, Ack, Stop: return slice >= 3;
                   default: return False;
                 endcase;
  // 放开 SCL 的那几份里线要是还低着，就是从机在按着不放。规范允许从机这么做
  // （3.1.9），主机必须等——时间不走。
  Bool stretched = sclFree && sclIn == 0;

  // 写方向上自己放手、想发 1 的那一位
  Bool sentHigh = ph == Bit0 && !rdDir && sh[7] == 1;

  rule stretch_timeout (cfg.timeout && ph != Idle && r.ctrl_en == 1 && stretched && r.tout_cfg_en == 1);
    if (stretchCnt >= r.tout_cfg_limit) begin
      ph         <= Idle;
      own        <= False;
      stretchCnt <= 0;
      toutHitPw.send;
    end else begin
      stretchCnt <= stretchCnt + 1;
    end
  endrule

  rule run (ph != Idle && r.ctrl_en == 1 && !stretched);
    if (cfg.timeout) stretchCnt <= 0;
    if (div != 0)
      div <= div - 1;
    else begin
      div <= r.presc;
      Bool last = slice == lastSlice(ph);
      slice <= last ? 0 : slice + 1;
      // 第 3 份末尾是 SCL 高段的中点
      if (slice == 3) begin
        if (ph == Bit0 && rdDir) sh <= {sh[6:0], sdaIn};
        if (ph == Ack) ackIn <= sdaIn;
        // 3.1.8：想发 1，线上却是 0，仲裁输了。两根线立刻放开、回到空闲，
        // 这一次事务作废，由软件等总线空闲后重来
        if (sentHigh && sdaIn == 0) begin
          ph   <= Idle;
          own  <= False;
          al   <= True;
          irqf <= True;
        end
      end
      if (last) begin
        case (ph)
          // 起始之后总是从第一位发起。原来不复位，前一个字节把计数留在 7，
          // 第二次起始只发一位就进应答：先写地址再重复起始去读，读的那一半就是坏的
          Start: begin ph <= Bit0; bitn <= 0; end
          Bit0: begin
            if (bitn == 7) ph <= Ack;
            else begin
              bitn <= bitn + 1;
              if (!rdDir) sh <= {sh[6:0], 1'b1};
            end
          end
          Ack: begin
            ph   <= doStop ? Stop : Idle;
            irqf <= True;
            // 读回来的字节进队列，软件读 rxdata 时再弹
            if (rdDir && rxq.notFull) rxq.enq(sh);
          end
          // 停止也是一次完成。原来只有应答相置 irqf，于是「只下停止」那条命令
          // 从不产生完成中断——软件等不到事务真正结束的那一下。
          Stop: begin ph <= Idle; own <= False; irqf <= True; end
        endcase
      end
    end
  endrule

  // volatile 字段：没有存储，硬件每拍驱动
  rule status;
    r.status_irqf_in((irqf || swIrq || (cfg.timeout && timedOut)) ? 1 : 0);
    r.status_tip_in(ph != Idle ? 1 : 0);
    r.status_al_in(al ? 1 : 0);
    r.status_busy_in(lineBusy ? 1 : 0);
    r.status_rxack_in(ackIn);
    r.rxdata_data_in(rxq.notEmpty ? rxq.first : 0);
    if (cfg.timeout) r.tout_sts_timed_out_in(pack(timedOut));
  endrule

  Bit#(8) f8 = fromInteger(valueOf(fifoDepth));
  rule drive_id;
    r.arch_id_in(32'h0600_0006);
    r.cap_in({ f8, 21'h0, pack(cfg.dmaReq), pack(cfg.timeout), pack(cfg.slave) });
    r.version_in(32'h0001_0000);
  endrule

  Bool addressed = cfg.slave && ph == Bit0 && !rdDir
                   && sh[7:1] == truncate(r.saddr);

  interface RegIf regs;
    method ActionValue#(RegRsp#(dw)) access(RegReq#(aw, dw) req);
      if (req.write && req.wstrb[0] == 1) begin
        Bit#(8) a = truncate(req.addr);
        if (a == 8'h1C && req.wdata[0] == 1) irqSetW <= True;
        if (a == 8'h20 && req.wdata[0] == 1) irqClrW <= True;
        if (cfg.timeout && a == 8'h24 && req.wdata[1] == 1) recoverW <= True;
        if (cfg.timeout && a == 8'h28 && req.wdata[1] == 1) toutClrW <= True;
      end
      let rsp <- r.regs.access(req);
      return rsp;
    endmethod
  endinterface
  interface I2cPins pins;
    method Bit#(1) scl_pull = ((ph == Idle && own) || (ph != Idle && !sclFree) || (cfg.timeout && recCnt[0] == 1)) ? 1 : 0;
    method Bit#(1) sda_pull;
      case (ph)
        Idle:  return 0;
        // 起始是 SCL 高着的时候拉低 SDA：前六份放着、后两份拉低
        Start: return (slice >= 6) ? 1 : 0;
        Bit0:  return (rdDir || sh[7] == 1) ? 0 : 1;
        // 读方向上 cmd.ack 说了要应答，主机就得把线拉低；不应答才放手。
        // 原来两个分支都落到「不是从机就放手」，于是主机永远发不出应答。
        Ack:   return rdDir ? (doAck ? 1 : 0) : (addressed ? 1 : 0);
        // 停止是 SCL 高着的时候放开 SDA：最后一份才放
        Stop:  return (slice < 5) ? 1 : 0;
      endcase
    endmethod
    method Action scl_in(Bit#(1) v); sclIn._write(v); endmethod
    method Action sda_in(Bit#(1) v); sdaIn._write(v); endmethod
  endinterface
  interface I2cDmaPins dma;
    method Bit#(1) tx_req = pack(cfg.dmaReq && txq.notFull);
    method Bit#(1) rx_req = pack(cfg.dmaReq && rxq.notEmpty);
  endinterface
  method Bool irq = (irqf || swIrq || (cfg.timeout && timedOut)) && r.ctrl_ien == 1;
endmodule

endpackage
