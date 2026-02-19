################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/USR/USB/Src/crc16_ccitt.c \
../Core/USR/USB/Src/usb_cmd.c \
../Core/USR/USB/Src/usb_proto.c \
../Core/USR/USB/Src/usb_transport_cdc.c 

OBJS += \
./Core/USR/USB/Src/crc16_ccitt.o \
./Core/USR/USB/Src/usb_cmd.o \
./Core/USR/USB/Src/usb_proto.o \
./Core/USR/USB/Src/usb_transport_cdc.o 

C_DEPS += \
./Core/USR/USB/Src/crc16_ccitt.d \
./Core/USR/USB/Src/usb_cmd.d \
./Core/USR/USB/Src/usb_proto.d \
./Core/USR/USB/Src/usb_transport_cdc.d 


# Each subdirectory must supply rules for building sources it contributes
Core/USR/USB/Src/%.o Core/USR/USB/Src/%.su Core/USR/USB/Src/%.cyclo: ../Core/USR/USB/Src/%.c Core/USR/USB/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32H7R3xx -DAPP_PD_ALLOW_NVM_WRITE=0 -c -I../Core/Inc -I../USB_DEVICE/App -I../USB_DEVICE/Target -I"../Core/USR/BSP/Inc" -I../Core/USR/DAC/Inc -I../Core/USR/PIX/Inc -I../Core/USR/USB/Inc -I"../Core/USR/APP/Inc" -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc/Legacy -I../../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../../Drivers/CMSIS/Device/ST/STM32H7RSxx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-USR-2f-USB-2f-Src

clean-Core-2f-USR-2f-USB-2f-Src:
	-$(RM) ./Core/USR/USB/Src/crc16_ccitt.cyclo ./Core/USR/USB/Src/crc16_ccitt.d ./Core/USR/USB/Src/crc16_ccitt.o ./Core/USR/USB/Src/crc16_ccitt.su ./Core/USR/USB/Src/usb_cmd.cyclo ./Core/USR/USB/Src/usb_cmd.d ./Core/USR/USB/Src/usb_cmd.o ./Core/USR/USB/Src/usb_cmd.su ./Core/USR/USB/Src/usb_proto.cyclo ./Core/USR/USB/Src/usb_proto.d ./Core/USR/USB/Src/usb_proto.o ./Core/USR/USB/Src/usb_proto.su ./Core/USR/USB/Src/usb_transport_cdc.cyclo ./Core/USR/USB/Src/usb_transport_cdc.d ./Core/USR/USB/Src/usb_transport_cdc.o ./Core/USR/USB/Src/usb_transport_cdc.su

.PHONY: clean-Core-2f-USR-2f-USB-2f-Src

