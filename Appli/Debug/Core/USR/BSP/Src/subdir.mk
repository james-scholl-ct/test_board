################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/USR/BSP/Src/bsp.c \
../Core/USR/BSP/Src/bsp_fast.c \
../Core/USR/BSP/Src/bsp_mpu.c \
../Core/USR/BSP/Src/bsp_stusb4500.c 

OBJS += \
./Core/USR/BSP/Src/bsp.o \
./Core/USR/BSP/Src/bsp_fast.o \
./Core/USR/BSP/Src/bsp_mpu.o \
./Core/USR/BSP/Src/bsp_stusb4500.o 

C_DEPS += \
./Core/USR/BSP/Src/bsp.d \
./Core/USR/BSP/Src/bsp_fast.d \
./Core/USR/BSP/Src/bsp_mpu.d \
./Core/USR/BSP/Src/bsp_stusb4500.d 


# Each subdirectory must supply rules for building sources it contributes
Core/USR/BSP/Src/%.o Core/USR/BSP/Src/%.su Core/USR/BSP/Src/%.cyclo: ../Core/USR/BSP/Src/%.c Core/USR/BSP/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32H7R3xx -DAPP_PD_ALLOW_NVM_WRITE=0 -c -I../Core/Inc -I../USB_DEVICE/App -I../USB_DEVICE/Target -I"../Core/USR/BSP/Inc" -I../Core/USR/DAC/Inc -I../Core/USR/PIX/Inc -I../Core/USR/USB/Inc -I"../Core/USR/APP/Inc" -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc/Legacy -I../../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../../Drivers/CMSIS/Device/ST/STM32H7RSxx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-USR-2f-BSP-2f-Src

clean-Core-2f-USR-2f-BSP-2f-Src:
	-$(RM) ./Core/USR/BSP/Src/bsp.cyclo ./Core/USR/BSP/Src/bsp.d ./Core/USR/BSP/Src/bsp.o ./Core/USR/BSP/Src/bsp.su ./Core/USR/BSP/Src/bsp_fast.cyclo ./Core/USR/BSP/Src/bsp_fast.d ./Core/USR/BSP/Src/bsp_fast.o ./Core/USR/BSP/Src/bsp_fast.su ./Core/USR/BSP/Src/bsp_mpu.cyclo ./Core/USR/BSP/Src/bsp_mpu.d ./Core/USR/BSP/Src/bsp_mpu.o ./Core/USR/BSP/Src/bsp_mpu.su ./Core/USR/BSP/Src/bsp_stusb4500.cyclo ./Core/USR/BSP/Src/bsp_stusb4500.d ./Core/USR/BSP/Src/bsp_stusb4500.o ./Core/USR/BSP/Src/bsp_stusb4500.su

.PHONY: clean-Core-2f-USR-2f-BSP-2f-Src

