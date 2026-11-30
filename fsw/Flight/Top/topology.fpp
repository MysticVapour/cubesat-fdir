module Flight {

  enum Ports_RateGroups {
    rg10Hz
    rg1Hz
    rg0_1Hz
  }

  deployment topology Flight {

    import CdhCore.Subtopology
    import ComCcsds.FramingSubtopology
    import FileHandling.Subtopology

    instance rg10Hz
    instance rg1Hz
    instance rg0_1Hz
    instance rateGroupDriver
    instance cmdSeq
    instance simHub

    command connections instance CdhCore.cmdDisp
    event connections instance CdhCore.events
    telemetry connections instance CdhCore.tlmSend
    text event connections instance CdhCore.textLogger
    health connections instance CdhCore.$health
    param connections instance FileHandling.prmDb
    time connections instance simHub

    connections ComCcsds_CdhCore {
      CdhCore.events.PktSend -> ComCcsds.comQueue.comPacketQueueIn[ComCcsds.Ports_ComPacketQueue.EVENTS]
      CdhCore.tlmSend.PktSend -> ComCcsds.comQueue.comPacketQueueIn[ComCcsds.Ports_ComPacketQueue.TELEMETRY]
      ComCcsds.fprimeRouter.commandOut -> CdhCore.cmdDisp.seqCmdBuff
      CdhCore.cmdDisp.seqCmdStatus -> ComCcsds.fprimeRouter.cmdResponseIn
    }

    connections ComCcsds_FileHandling {
      FileHandling.fileDownlink.bufferSendOut -> ComCcsds.comQueue.bufferQueueIn[ComCcsds.Ports_ComBufferQueue.FILE]
      ComCcsds.comQueue.bufferReturnOut[ComCcsds.Ports_ComBufferQueue.FILE] -> FileHandling.fileDownlink.bufferReturn
      ComCcsds.fprimeRouter.fileOut -> FileHandling.fileUplink.bufferSendIn
      FileHandling.fileUplink.bufferSendOut -> ComCcsds.fprimeRouter.fileBufferReturnIn
    }

    # SimHub is the radio modem: it replaces ComStub + byte-stream driver
    connections Radio {
      ComCcsds.framer.dataOut -> simHub.dataIn
      simHub.dataReturnOut -> ComCcsds.framer.dataReturnIn
      simHub.comStatusOut -> ComCcsds.framer.comStatusIn
      simHub.dataOut -> ComCcsds.frameAccumulator.dataIn
      ComCcsds.frameAccumulator.dataReturnOut -> simHub.dataReturnIn
      simHub.allocate -> ComCcsds.commsBufferManager.bufferGetCallee
      simHub.deallocate -> ComCcsds.commsBufferManager.bufferSendIn
    }

    connections RateGroups {
      simHub.cycleOut -> rateGroupDriver.CycleIn

      rateGroupDriver.CycleOut[Ports_RateGroups.rg10Hz] -> rg10Hz.CycleIn

      rateGroupDriver.CycleOut[Ports_RateGroups.rg1Hz] -> rg1Hz.CycleIn
      rg1Hz.RateGroupMemberOut[0] -> CdhCore.cmdDisp.run
      rg1Hz.RateGroupMemberOut[1] -> cmdSeq.schedIn
      rg1Hz.RateGroupMemberOut[2] -> FileHandling.fileDownlink.Run
      rg1Hz.RateGroupMemberOut[3] -> ComCcsds.comQueue.run
      rg1Hz.RateGroupMemberOut[4] -> ComCcsds.aggregator.timeout
      rg1Hz.RateGroupMemberOut[5] -> CdhCore.tlmSend.Run

      rateGroupDriver.CycleOut[Ports_RateGroups.rg0_1Hz] -> rg0_1Hz.CycleIn
      rg0_1Hz.RateGroupMemberOut[0] -> CdhCore.$health.Run
      rg0_1Hz.RateGroupMemberOut[1] -> ComCcsds.commsBufferManager.schedIn
      rg0_1Hz.RateGroupMemberOut[2] -> FileHandling.fileManager.schedIn
    }

    connections Watchdog {
      CdhCore.$health.WdogStroke -> simHub.wdogStroke
    }

    connections CdhCore_cmdSeq {
      cmdSeq.comCmdOut -> CdhCore.cmdDisp.seqCmdBuff
      CdhCore.cmdDisp.seqCmdStatus -> cmdSeq.cmdResponseIn
    }
  }
}
