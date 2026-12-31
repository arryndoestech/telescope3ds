@ Luma3DS custom system calls used by the app (see sysmodules/rosalina/include/csvc.h)
.arm
.section .text.svcControlService, "ax", %progbits
.global svcControlService
.type svcControlService, %function
.align 2
svcControlService:
    svc 0xB0
    bx lr
