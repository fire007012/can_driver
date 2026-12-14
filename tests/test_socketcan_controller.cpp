#include <gtest/gtest.h>
#include <cerrno>
#include <can_driver/SocketCanController.h>
#include <linux/can.h>
#include <linux/can/error.h>

// 通过友元访问私有转换函数，直接验证协议层与 socketcan 帧的互转。
class SocketCanControllerTestAccessor {
public:
  static can_frame toSock(SocketCanController& c, const CanTransport::Frame& f){ return c.toLinuxCanFrame(f); }
  static CanTransport::Frame fromSock(SocketCanController& c, const can_frame& f){ return c.fromLinuxCanFrame(f); }
  static void dispatch(SocketCanController& c, const CanTransport::Frame& f){ c.dispatchReceive(f); }
  static bool localLoopback(){ return SocketCanController::shouldEnableLocalLoopback(); }
  static bool recvOwn(bool loopback){ return SocketCanController::shouldReceiveOwnMessages(loopback); }
  static bool isBackpressure(int errorCode){ return SocketCanController::isBackpressureSendError(errorCode); }
  static bool isLinkUnavailable(int errorCode){ return SocketCanController::isLinkUnavailableSendError(errorCode); }
  static SocketCanController::Stats stats(SocketCanController& c){ return c.snapshotStats(); }
  static void handleFrame(SocketCanController& c, const can_frame& f){ c.handleReceivedFrame(f); }
  static void recordTraffic(SocketCanController& c, std::uint32_t bits, std::int64_t nowNs){
    c.recordBusTrafficBits(bits, nowNs);
  }
  static void seedStats(SocketCanController& c){
    c.txOkCount_.store(3);
    c.txBackpressureCount_.store(2);
    c.txLinkUnavailableCount_.store(1);
    c.txErrorCount_.store(4);
    c.txPartialCount_.store(5);
    c.rxOkCount_.store(6);
    c.rxErrorCount_.store(7);
    c.rxShortReadCount_.store(8);
    c.busOffCount_.store(2);
    c.lastTxLinkUnavailableSteadyNs_.store(10);
    c.lastRxSteadyNs_.store(9);
    c.lastBusOffSteadyNs_.store(11);
  }
};

TEST(SocketCanController, EncodeDecodeRoundtripAndBounds){
  // dlc=10 时应被截断到 8，且 encode/decode 内容保持一致。
  SocketCanController ctrl;
  CanTransport::Frame f{}; f.id=0x123; f.isExtended=true; f.isRemoteRequest=false; f.dlc=10; // >8
  for(size_t i=0;i<f.data.size();++i) f.data[i]=static_cast<uint8_t>(i+1);

  auto sf = SocketCanControllerTestAccessor::toSock(ctrl,f);
  EXPECT_EQ((sf.can_id & CAN_EFF_MASK),f.id);
  EXPECT_NE((sf.can_id & CAN_EFF_FLAG),0u);
  EXPECT_EQ((sf.can_id & CAN_RTR_FLAG),0u);
  EXPECT_LE(sf.can_dlc,8);
  for(size_t i=0;i<sf.can_dlc;++i) EXPECT_EQ(sf.data[i], f.data[i]);

  auto back = SocketCanControllerTestAccessor::fromSock(ctrl,sf);
  EXPECT_EQ(back.id,f.id);
  EXPECT_TRUE(back.isExtended);
  EXPECT_FALSE(back.isRemoteRequest);
  EXPECT_EQ(back.dlc,sf.can_dlc);
  for(size_t i=0;i<back.dlc;++i) EXPECT_EQ(back.data[i], sf.data[i]);
}

TEST(SocketCanController, HandlerLifecycleAndDispatch){
  // 验证注册、分发、移除和 no-op 分支。
  SocketCanController ctrl;
  size_t called=0;
  auto id = ctrl.addReceiveHandler([&](const CanTransport::Frame&){ ++called; });
  EXPECT_NE(id,0u);

  CanTransport::Frame f{}; f.id=1; f.dlc=1; f.data[0]=0xAA;
  SocketCanControllerTestAccessor::dispatch(ctrl,f);
  EXPECT_EQ(called,1u);

  ctrl.removeReceiveHandler(id);
  SocketCanControllerTestAccessor::dispatch(ctrl,f);
  EXPECT_EQ(called,1u);

  ctrl.removeReceiveHandler(0); // no-op
}

TEST(SocketCanController, ShutdownResetsState){
  // shutdown 后 handler ID 和统计都应回到初始态。
  SocketCanController ctrl;
  auto id1 = ctrl.addReceiveHandler([](auto const&){});
  ctrl.removeReceiveHandler(id1);
  SocketCanControllerTestAccessor::seedStats(ctrl);
  ctrl.shutdown();
  auto id2 = ctrl.addReceiveHandler([](auto const&){});
  EXPECT_EQ(id2,1u);

  const auto stats = SocketCanControllerTestAccessor::stats(ctrl);
  EXPECT_EQ(stats.txOk, 0u);
  EXPECT_EQ(stats.txBackpressure, 0u);
  EXPECT_EQ(stats.txLinkUnavailable, 0u);
  EXPECT_EQ(stats.txError, 0u);
  EXPECT_EQ(stats.txPartial, 0u);
  EXPECT_EQ(stats.rxOk, 0u);
  EXPECT_EQ(stats.rxError, 0u);
  EXPECT_EQ(stats.rxShortRead, 0u);
  EXPECT_EQ(stats.busOffCount, 0u);
  EXPECT_EQ(stats.lastTxLinkUnavailableSteadyNs, 0);
  EXPECT_EQ(stats.lastRxSteadyNs, 0);
  EXPECT_EQ(stats.lastBusOffSteadyNs, 0);
  EXPECT_DOUBLE_EQ(stats.estimatedBusLoad, 0.0);
}

TEST(SocketCanController, LoopbackPolicyPreservesLocalSniffing){
  EXPECT_TRUE(SocketCanControllerTestAccessor::localLoopback());
  EXPECT_FALSE(SocketCanControllerTestAccessor::recvOwn(false));
  EXPECT_TRUE(SocketCanControllerTestAccessor::recvOwn(true));
}

TEST(SocketCanController, SendErrorClassificationMatchesNonBlockingPolicy){
  EXPECT_TRUE(SocketCanControllerTestAccessor::isBackpressure(EAGAIN));
  EXPECT_TRUE(SocketCanControllerTestAccessor::isBackpressure(EWOULDBLOCK));
  EXPECT_TRUE(SocketCanControllerTestAccessor::isBackpressure(ENOBUFS));
  EXPECT_FALSE(SocketCanControllerTestAccessor::isBackpressure(EINVAL));

  EXPECT_TRUE(SocketCanControllerTestAccessor::isLinkUnavailable(ENETDOWN));
  EXPECT_TRUE(SocketCanControllerTestAccessor::isLinkUnavailable(ENODEV));
  EXPECT_TRUE(SocketCanControllerTestAccessor::isLinkUnavailable(ENXIO));
  EXPECT_FALSE(SocketCanControllerTestAccessor::isLinkUnavailable(EBUSY));
}

TEST(SocketCanController, ErrorFrameIncrementsRxErrorWithoutDataDispatch) {
  SocketCanController ctrl;
  std::size_t dataFrames = 0;
  std::size_t errorFrames = 0;
  canid_t lastErrId = 0;
  ctrl.addReceiveHandler([&](const CanTransport::Frame &) { ++dataFrames; });
  ctrl.setErrorFrameHandler([&](const struct can_frame &frame) {
    ++errorFrames;
    lastErrId = frame.can_id;
  });

  struct can_frame errFrame {};
  errFrame.can_id = CAN_ERR_FLAG | CAN_ERR_BUSOFF;
  errFrame.can_dlc = CAN_ERR_DLC;
  SocketCanControllerTestAccessor::handleFrame(ctrl, errFrame);

  auto stats = SocketCanControllerTestAccessor::stats(ctrl);
  EXPECT_EQ(stats.rxError, 1u);
  EXPECT_EQ(stats.busOffCount, 1u);
  EXPECT_GT(stats.lastBusOffSteadyNs, 0);
  EXPECT_EQ(stats.rxOk, 0u);
  EXPECT_EQ(stats.lastRxSteadyNs, 0);
  EXPECT_EQ(errorFrames, 1u);
  EXPECT_EQ(lastErrId, errFrame.can_id);
  EXPECT_EQ(dataFrames, 0u);

  struct can_frame dataFrame {};
  dataFrame.can_id = 0x141u;
  dataFrame.can_dlc = 2;
  dataFrame.data[0] = 0xAA;
  dataFrame.data[1] = 0x55;
  SocketCanControllerTestAccessor::handleFrame(ctrl, dataFrame);

  stats = SocketCanControllerTestAccessor::stats(ctrl);
  EXPECT_EQ(stats.rxError, 1u);
  EXPECT_EQ(stats.busOffCount, 1u);
  EXPECT_EQ(stats.rxOk, 1u);
  EXPECT_GT(stats.lastRxSteadyNs, 0);
  EXPECT_EQ(errorFrames, 1u);
  EXPECT_EQ(dataFrames, 1u);
}

TEST(SocketCanController, EstimatesBusLoadAcrossOneSecondWindow) {
  SocketCanController ctrl;
  ctrl.setBitrate(1000000u);

  EXPECT_EQ(SocketCanController::estimateCanFrameBits(8, false), 130u);
  EXPECT_EQ(SocketCanController::estimateCanFrameBits(0, false), 53u);
  EXPECT_EQ(SocketCanController::estimateCanFrameBits(8, true), 154u);

  const std::int64_t t0 = 1000000000LL;
  SocketCanControllerTestAccessor::recordTraffic(ctrl, 250000u, t0);
  SocketCanControllerTestAccessor::recordTraffic(ctrl, 350000u, t0 + 1000000000LL);

  const auto stats = SocketCanControllerTestAccessor::stats(ctrl);
  EXPECT_NEAR(stats.estimatedBusLoad, 0.60, 1e-6);
}
