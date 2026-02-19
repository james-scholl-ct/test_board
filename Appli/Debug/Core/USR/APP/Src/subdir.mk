################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/USR/APP/Src/app.c \
../Core/USR/APP/Src/app_evt.c \
../Core/USR/APP/Src/app_isr.c \
../Core/USR/APP/Src/indicator.c \
../Core/USR/APP/Src/svc_key.c \
../Core/USR/APP/Src/svc_pd.c \
../Core/USR/APP/Src/svc_pd_cfg.c \
../Core/USR/APP/Src/svc_power.c \
../Core/USR/APP/Src/svc_usb_data.c \
../Core/USR/APP/Src/svc_usb_proto.c \
../Core/USR/APP/Src/sys_fsm.c 

OBJS += \
./Core/USR/APP/Src/app.o \
./Core/USR/APP/Src/app_evt.o \
./Core/USR/APP/Src/app_isr.o \
./Core/USR/APP/Src/indicator.o \
./Core/USR/APP/Src/svc_key.o \
./Core/USR/APP/Src/svc_pd.o \
./Core/USR/APP/Src/svc_pd_cfg.o \
./Core/USR/APP/Src/svc_power.o \
./Core/USR/APP/Src/svc_usb_data.o \
./Core/USR/APP/Src/svc_usb_proto.o \
./Core/USR/APP/Src/sys_fsm.o 

C_DEPS += \
./Core/USR/APP/Src/app.d \
./Core/USR/APP/Src/app_evt.d \
./Core/USR/APP/Src/app_isr.d \
./Core/USR/APP/Src/indicator.d \
./Core/USR/APP/Src/svc_key.d \
./Core/USR/APP/Src/svc_pd.d \
./Core/USR/APP/Src/svc_pd_cfg.d \
./Core/USR/APP/Src/svc_power.d \
./Core/USR/APP/Src/svc_usb_data.d \
./Core/USR/APP/Src/svc_usb_proto.d \
./Core/USR/APP/Src/sys_fsm.d 


# Each subdirectory must supply rules for building sources it contributes
Core/USR/APP/Src/%.o Core/USR/APP/Src/%.su Core/USR/APP/Src/%.cyclo: ../Core/USR/APP/Src/%.c Core/USR/APP/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32H7R3xx -DAPP_PD_ALLOW_NVM_WRITE=0 -c -I../Core/Inc -I../USB_DEVICE/App -I../USB_DEVICE/Target -I"../Core/USR/BSP/Inc" -I../Core/USR/DAC/Inc -I../Core/USR/PIX/Inc -I../Core/USR/USB/Inc -I"../Core/USR/APP/Inc" -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc/Legacy -I../../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../../Drivers/CMSIS/Device/ST/STM32H7RSxx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-USR-2f-APP-2f-Src

clean-Core-2f-USR-2f-APP-2f-Src:
	-$(RM) ./Core/USR/APP/Src/app.cyclo ./Core/USR/APP/Src/app.d ./Core/USR/APP/Src/app.o ./Core/USR/APP/Src/app.su ./Core/USR/APP/Src/app_evt.cyclo ./Core/USR/APP/Src/app_evt.d ./Core/USR/APP/Src/app_evt.o ./Core/USR/APP/Src/app_evt.su ./Core/USR/APP/Src/app_isr.cyclo ./Core/USR/APP/Src/app_isr.d ./Core/USR/APP/Src/app_isr.o ./Core/USR/APP/Src/app_isr.su ./Core/USR/APP/Src/indicator.cyclo ./Core/USR/APP/Src/indicator.d ./Core/USR/APP/Src/indicator.o ./Core/USR/APP/Src/indicator.su ./Core/USR/APP/Src/svc_key.cyclo ./Core/USR/APP/Src/svc_key.d ./Core/USR/APP/Src/svc_key.o ./Core/USR/APP/Src/svc_key.su ./Core/USR/APP/Src/svc_pd.cyclo ./Core/USR/APP/Src/svc_pd.d ./Core/USR/APP/Src/svc_pd.o ./Core/USR/APP/Src/svc_pd.su ./Core/USR/APP/Src/svc_pd_cfg.cyclo ./Core/USR/APP/Src/svc_pd_cfg.d ./Core/USR/APP/Src/svc_pd_cfg.o ./Core/USR/APP/Src/svc_pd_cfg.su ./Core/USR/APP/Src/svc_power.cyclo ./Core/USR/APP/Src/svc_power.d ./Core/USR/APP/Src/svc_power.o ./Core/USR/APP/Src/svc_power.su ./Core/USR/APP/Src/svc_usb_data.cyclo ./Core/USR/APP/Src/svc_usb_data.d ./Core/USR/APP/Src/svc_usb_data.o ./Core/USR/APP/Src/svc_usb_data.su ./Core/USR/APP/Src/svc_usb_proto.cyclo ./Core/USR/APP/Src/svc_usb_proto.d ./Core/USR/APP/Src/svc_usb_proto.o ./Core/USR/APP/Src/svc_usb_proto.su ./Core/USR/APP/Src/sys_fsm.cyclo ./Core/USR/APP/Src/sys_fsm.d ./Core/USR/APP/Src/sys_fsm.o ./Core/USR/APP/Src/sys_fsm.su

.PHONY: clean-Core-2f-USR-2f-APP-2f-Src

