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
    instance adcs
    instance modeMgr
    instance eps
    instance limitMon
    instance tlmSplit
    instance evtSplit
    instance recorder
    instance uplinkGate
    instance fdir

    command connections instance CdhCore.cmdDisp
    event connections instance CdhCore.events
    telemetry connections instance CdhCore.tlmSend
    text event connections instance CdhCore.textLogger
    health connections instance CdhCore.$health
    param connections instance FileHandling.prmDb
    time connections instance simHub

    connections ComCcsds_CdhCore {
      CdhCore.events.PktSend -> evtSplit.comIn
      evtSplit.comOut[0] -> recorder.evtIn
      recorder.evtOut -> ComCcsds.comQueue.comPacketQueueIn[ComCcsds.Ports_ComPacketQueue.EVENTS]
      evtSplit.comOut[1] -> simHub.egseIn
      CdhCore.tlmSend.PktSend -> tlmSplit.comIn
      tlmSplit.comOut[0] -> recorder.tlmIn
      recorder.tlmOut -> ComCcsds.comQueue.comPacketQueueIn[ComCcsds.Ports_ComPacketQueue.TELEMETRY]
      tlmSplit.comOut[1] -> simHub.egseIn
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
      simHub.dataOut -> uplinkGate.dataIn
      uplinkGate.dataOut -> ComCcsds.frameAccumulator.dataIn
      ComCcsds.frameAccumulator.dataReturnOut -> uplinkGate.dataReturnIn
      uplinkGate.dataReturnOut -> simHub.dataReturnIn
      simHub.allocate -> ComCcsds.commsBufferManager.bufferGetCallee
      simHub.deallocate -> ComCcsds.commsBufferManager.bufferSendIn
    }

    connections RateGroups {
      simHub.cycleOut -> rateGroupDriver.CycleIn

      rateGroupDriver.CycleOut[Ports_RateGroups.rg10Hz] -> rg10Hz.CycleIn
      rg10Hz.RateGroupMemberOut[0] -> adcs.run
      rg10Hz.RateGroupMemberOut[1] -> recorder.run
      rg10Hz.RateGroupMemberOut[2] -> fdir.run   # decimates to 1 Hz; runs before the limit monitor

      rateGroupDriver.CycleOut[Ports_RateGroups.rg1Hz] -> rg1Hz.CycleIn
      rg1Hz.RateGroupMemberOut[0] -> CdhCore.cmdDisp.run
      rg1Hz.RateGroupMemberOut[1] -> cmdSeq.schedIn
      rg1Hz.RateGroupMemberOut[2] -> FileHandling.fileDownlink.Run
      rg1Hz.RateGroupMemberOut[3] -> ComCcsds.comQueue.run
      rg1Hz.RateGroupMemberOut[4] -> ComCcsds.aggregator.timeout
      rg1Hz.RateGroupMemberOut[5] -> modeMgr.run
      rg1Hz.RateGroupMemberOut[6] -> eps.run
      rg1Hz.RateGroupMemberOut[7] -> limitMon.run
      rg1Hz.RateGroupMemberOut[8] -> CdhCore.$health.Run
      rg1Hz.RateGroupMemberOut[9] -> CdhCore.tlmSend.Run

      rateGroupDriver.CycleOut[Ports_RateGroups.rg0_1Hz] -> rg0_1Hz.CycleIn
      rg0_1Hz.RateGroupMemberOut[0] -> ComCcsds.commsBufferManager.schedIn
      rg0_1Hz.RateGroupMemberOut[1] -> FileHandling.fileManager.schedIn
    }

    connections Avionics {
      adcs.devRead -> simHub.devRead
      adcs.devWrite -> simHub.devWrite
      eps.devRead -> simHub.devRead
      eps.devWrite -> simHub.devWrite
      modeMgr.devRead -> simHub.devRead
      recorder.devRead -> simHub.devRead
      modeMgr.modeOut[0] -> adcs.modeIn
      modeMgr.modeOut[1] -> limitMon.modeIn
      modeMgr.loadReq -> eps.loadReq
      modeMgr.adcsStatus -> adcs.statusGet
      limitMon.tlmGet -> CdhCore.tlmSend.TlmGet
      limitMon.seqRun -> cmdSeq.seqRunIn
      cmdSeq.seqDone -> limitMon.seqDone
    }

    connections Fdir {
      fdir.adcsHealth -> adcs.healthGet
      fdir.adcsPermit -> adcs.permitIn
      fdir.epsHealth -> eps.healthGet
      fdir.modeCtl -> modeMgr.fdirCtl
      fdir.limitCtl -> limitMon.fdirCtl
      fdir.scrub[0] -> adcs.scrub
      fdir.scrub[1] -> eps.scrub
      fdir.scrub[2] -> limitMon.scrub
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
