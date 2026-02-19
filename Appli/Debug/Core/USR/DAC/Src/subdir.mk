################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/USR/DAC/Src/dac_sh.c \
../Core/USR/DAC/Src/dac_sh_engine.c 

OBJS += \
./Core/USR/DAC/Src/dac_sh.o \
./Core/USR/DAC/Src/dac_sh_engine.o 

C_DEPS += \
./Core/USR/DAC/Src/dac_sh.d \
./Core/USR/DAC/Src/dac_sh_engine.d 


# Each subdirectory must supply rules for building sources it contributes
Core/USR/DAC/Src/%.o Core/USR/DAC/Src/%.su Core/USR/DAC/Src/%.cyclo: ../Core/USR/DAC/Src/%.c Core/USR/DAC/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32H7R3xx -DAPP_PD_ALLOW_NVM_WRITE=0 -c -I../Core/Inc -I../USB_DEVICE/App -I../USB_DEVICE/Target -I"../Core/USR/BSP/Inc" -I../Core/USR/DAC/Inc -I../Core/USR/PIX/Inc -I../Core/USR/USB/Inc -I"../Core/USR/APP/Inc" -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc/Legacy -I../../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../../Drivers/CMSIS/Device/ST/STM32H7RSxx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-USR-2f-DAC-2f-Src

clean-Core-2f-USR-2f-DAC-2f-Src:
	-$(RM) ./Core/USR/DAC/Src/dac_sh.cyclo ./Core/USR/DAC/Src/dac_sh.d ./Core/USR/DAC/Src/dac_sh.o ./Core/USR/DAC/Src/dac_sh.su ./Core/USR/DAC/Src/dac_sh_engine.cyclo ./Core/USR/DAC/Src/dac_sh_engine.d ./Core/USR/DAC/Src/dac_sh_engine.o ./Core/USR/DAC/Src/dac_sh_engine.su

.PHONY: clean-Core-2f-USR-2f-DAC-2f-Src

