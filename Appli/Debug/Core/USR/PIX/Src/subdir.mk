################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/USR/PIX/Src/pixel_code.c \
../Core/USR/PIX/Src/pixel_map_3072.c \
../Core/USR/PIX/Src/pixel_table.c \
../Core/USR/PIX/Src/pixel_voltage.c 

OBJS += \
./Core/USR/PIX/Src/pixel_code.o \
./Core/USR/PIX/Src/pixel_map_3072.o \
./Core/USR/PIX/Src/pixel_table.o \
./Core/USR/PIX/Src/pixel_voltage.o 

C_DEPS += \
./Core/USR/PIX/Src/pixel_code.d \
./Core/USR/PIX/Src/pixel_map_3072.d \
./Core/USR/PIX/Src/pixel_table.d \
./Core/USR/PIX/Src/pixel_voltage.d 


# Each subdirectory must supply rules for building sources it contributes
Core/USR/PIX/Src/%.o Core/USR/PIX/Src/%.su Core/USR/PIX/Src/%.cyclo: ../Core/USR/PIX/Src/%.c Core/USR/PIX/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m7 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32H7R3xx -DAPP_PD_ALLOW_NVM_WRITE=0 -c -I../Core/Inc -I../USB_DEVICE/App -I../USB_DEVICE/Target -I"../Core/USR/BSP/Inc" -I../Core/USR/DAC/Inc -I../Core/USR/PIX/Inc -I../Core/USR/USB/Inc -I"../Core/USR/APP/Inc" -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc -I../../Drivers/STM32H7RSxx_HAL_Driver/Inc/Legacy -I../../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../../Drivers/CMSIS/Device/ST/STM32H7RSxx/Include -I../../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv5-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-USR-2f-PIX-2f-Src

clean-Core-2f-USR-2f-PIX-2f-Src:
	-$(RM) ./Core/USR/PIX/Src/pixel_code.cyclo ./Core/USR/PIX/Src/pixel_code.d ./Core/USR/PIX/Src/pixel_code.o ./Core/USR/PIX/Src/pixel_code.su ./Core/USR/PIX/Src/pixel_map_3072.cyclo ./Core/USR/PIX/Src/pixel_map_3072.d ./Core/USR/PIX/Src/pixel_map_3072.o ./Core/USR/PIX/Src/pixel_map_3072.su ./Core/USR/PIX/Src/pixel_table.cyclo ./Core/USR/PIX/Src/pixel_table.d ./Core/USR/PIX/Src/pixel_table.o ./Core/USR/PIX/Src/pixel_table.su ./Core/USR/PIX/Src/pixel_voltage.cyclo ./Core/USR/PIX/Src/pixel_voltage.d ./Core/USR/PIX/Src/pixel_voltage.o ./Core/USR/PIX/Src/pixel_voltage.su

.PHONY: clean-Core-2f-USR-2f-PIX-2f-Src

