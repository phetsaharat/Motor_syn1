
void QEI_Initialize(void)
{
    QEI_CFG_Type qeiConfig;
    QEI_RELOADCFG_Type reloadConfig;

    for (unsigned int i = 0; i < sizeof(qeiPins) / sizeof(PINSEL_CFG_Type); i++) {
        PINSEL_ConfigPin((PINSEL_CFG_Type *)&qeiPins[i]);
    }

    QEI_ConfigStructInit(&qeiConfig);
    qeiConfig.SignalMode = QEI_SIGNALMODE_QUAD;
    qeiConfig.CaptureMode = QEI_CAPMODE_4X;
//		LPC_QEI->QEICON = (1 << 3);
		
    QEI_Init(LPC_QEI, &qeiConfig);
		
    QEI_SetMaxPosition(LPC_QEI, 10000-1);

    reloadConfig.ReloadOption = QEI_TIMERRELOAD_USVAL;
    reloadConfig.ReloadValue = 1000;  //1ms
    QEI_SetTimerReload(LPC_QEI, &reloadConfig);
//    LPC_QEI->QEICON |= (1 << 0);
		
		QEI_IntCmd(LPC_QEI, QEI_INTFLAG_TIM_Int, ENABLE);
		NVIC_EnableIRQ(QEI_IRQn);
}

uint8_t QEI_GetDirection(LPC_QEI_TypeDef *QEIx) {
    return (QEIx->QEISTAT & QEI_STATUS_DIR) ? 1 : 0;
}