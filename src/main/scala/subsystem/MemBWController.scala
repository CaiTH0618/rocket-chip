// See LICENSE.SiFive for license details.

package freechips.rocketchip.subsystem

import chisel3._
import chisel3.util.{Queue, Valid, log2Ceil}

import org.chipsalliance.cde.config.{Field, Parameters}
import org.chipsalliance.diplomacy.lazymodule.LazyModule

import freechips.rocketchip.amba.axi4.{AXI4AdapterNode, AXI4Bundle, AXI4BundleParameters}
import freechips.rocketchip.diplomacy.AddressSet
import freechips.rocketchip.prci.{ClockSinkDomain, ClockSinkParameters}
import freechips.rocketchip.regmapper.{RegField, RegWriteFn}
import freechips.rocketchip.resources.SimpleDevice
import freechips.rocketchip.tilelink.TLRegisterNode

case object MemBWControllerKey extends Field[Option[BigInt]](None)

class MemBWStats extends Bundle {
  val cycles = UInt(64.W)
  val readBytes = UInt(64.W)
  val writeBytes = UInt(64.W)
  val readLimitedCycles = UInt(64.W)
  val writeLimitedCycles = UInt(64.W)
}

/** Shape the AXI data channels with a shared bucket. Charge the full bus width per beat. */
class MemBWLimiter(params: AXI4BundleParameters) extends Module {
  require(params.dataBits % 8 == 0)
  private val beatBytes = params.dataBits / 8
  private val beatCost = beatBytes * 1000
  val maxRate = 2 * beatCost
  private val creditWidth = log2Ceil(maxRate + 1)

  val io = IO(new Bundle {
    val in = Flipped(new AXI4Bundle(params))
    val out = new AXI4Bundle(params)
    val configure = Flipped(Valid(UInt(32.W)))
    val finish = Input(Bool())
    val rate = Output(UInt(32.W))
    val snapshot = Output(new MemBWStats)
  })

  io.out.aw <> io.in.aw
  io.out.ar <> io.in.ar
  io.in.b <> io.out.b

  val rate = RegInit(0.U(creditWidth.W))
  val credit = RegInit(0.U(creditWidth.W))
  val preferWrite = RegInit(false.B)
  val measuring = RegInit(false.B)
  val stats = RegInit(0.U.asTypeOf(new MemBWStats))
  val snapshot = RegInit(0.U.asTypeOf(new MemBWStats))
  io.rate := rate
  io.snapshot := snapshot

  // The empty queues pass through immediately. If the receiver stalls after
  // a grant, the queue holds the already charged beat and keeps VALID asserted.
  val read = Module(new Queue(chiselTypeOf(io.out.r.bits), 1, pipe = true, flow = true))
  val write = Module(new Queue(chiselTypeOf(io.in.w.bits), 1, pipe = true, flow = true))
  io.in.r <> read.io.deq
  io.out.w <> write.io.deq
  read.io.enq.bits := io.out.r.bits
  write.io.enq.bits := io.in.w.bits

  val readDemand = io.out.r.valid && read.io.enq.ready
  val writeDemand = io.in.w.valid && write.io.enq.ready
  val available = credit +& rate
  val bypass = rate === 0.U
  val oneBeat = available >= beatCost.U
  val twoBeats = available >= maxRate.U
  val allowRead = bypass || (oneBeat && (!writeDemand || !preferWrite || twoBeats))
  val allowWrite = bypass || (oneBeat && (!readDemand || preferWrite || twoBeats))
  read.io.enq.valid := io.out.r.valid && allowRead
  write.io.enq.valid := io.in.w.valid && allowWrite
  io.out.r.ready := read.io.enq.ready && allowRead
  io.in.w.ready := write.io.enq.ready && allowWrite
  val grantRead = read.io.enq.fire
  val grantWrite = write.io.enq.fire

  val spent = Mux(grantRead && grantWrite, maxRate.U, Mux(grantRead || grantWrite, beatCost.U, 0.U))
  val remaining = available - spent
  when (!bypass) {
    // Apply the idle credit cap after spending so fractional beats carry over.
    credit := Mux(remaining > maxRate.U, maxRate.U, remaining)
    when (readDemand && writeDemand && (grantRead =/= grantWrite)) {
      preferWrite := grantRead
    }
  }

  when (measuring) {
    stats.cycles := stats.cycles + 1.U
    stats.readBytes := stats.readBytes + Mux(io.in.r.fire, beatBytes.U, 0.U)
    stats.writeBytes := stats.writeBytes + Mux(io.out.w.fire, beatBytes.U, 0.U)
    stats.readLimitedCycles := stats.readLimitedCycles + (readDemand && !grantRead).asUInt
    stats.writeLimitedCycles := stats.writeLimitedCycles + (writeDemand && !grantWrite).asUInt
  }

  when (io.configure.valid && io.configure.bits <= maxRate.U) {
    rate := io.configure.bits
    credit := 0.U
    preferWrite := false.B
    measuring := true.B
    stats := 0.U.asTypeOf(new MemBWStats)
  }
  when (io.finish) {
    snapshot := stats
    rate := 0.U
    credit := 0.U
    measuring := false.B
  }
}

/** One External Memory port, with independently reachable TileLink control registers. */
class MemBWController(base: BigInt, controlBeatBytes: Int)(implicit p: Parameters)
    extends ClockSinkDomain(ClockSinkParameters(name = Some("mem_bw"))) {
  require(base % 4096 == 0)
  private val device = new SimpleDevice("mem-bw-controller", Seq("chipyard,mem-bw-controller"))
  val controlNode = TLRegisterNode(Seq(AddressSet(base, 4095)), device, beatBytes = controlBeatBytes)
  val axiNode = AXI4AdapterNode()

  override lazy val module = new Impl {
    withClockAndReset(clock, reset) {
      val (in, _) = axiNode.in.head
      val (out, _) = axiNode.out.head
      val limiter = Module(new MemBWLimiter(in.params))
      limiter.io.in <> in
      out <> limiter.io.out

      limiter.io.configure.valid := false.B
      limiter.io.configure.bits := 0.U
      limiter.io.finish := false.B
      val configure = RegWriteFn((valid: Bool, value: UInt) => {
        limiter.io.configure.valid := valid
        limiter.io.configure.bits := value
        true.B
      })
      val finish = RegWriteFn((valid: Bool, value: UInt) => {
        limiter.io.finish := valid && value(0)
        true.B
      })

      val snapshot = limiter.io.snapshot
      val counters = Seq(snapshot.cycles, snapshot.readBytes, snapshot.writeBytes,
        snapshot.readLimitedCycles, snapshot.writeLimitedCycles)
      controlNode.regmap((Seq(
        0x00 -> Seq(RegField.r(32, "h4d425731".U)),
        0x04 -> Seq(RegField.r(32, limiter.maxRate.U)),
        0x08 -> Seq(RegField(32, limiter.io.rate, configure)),
        0x0c -> Seq(RegField.w(32, finish))
      ) ++ counters.zipWithIndex.flatMap { case (counter, index) =>
        val offset = 0x10 + 8 * index
        Seq(offset -> Seq(RegField.r(32, counter(31, 0))),
          (offset + 4) -> Seq(RegField.r(32, counter(63, 32))))
      }): _*)
    }
  }
}
