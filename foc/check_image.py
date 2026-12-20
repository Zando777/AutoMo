"""PlatformIO post-link check for AutoMo's single STM32 UART interface."""

import subprocess

Import("env")  # noqa: F821 - SCons supplies Import and env


def check_image(source, target, env):
    listing = subprocess.check_output(
        [env.WhereIs("arm-none-eabi-nm"), "--defined-only", str(target[0])], text=True
    )
    # The startup vector includes weak aliases for unused interrupts.
    symbols = {row.split()[-1] for row in listing.splitlines() if row.split()[-2] != "W"}
    required = {"UART2_Init", "USART2_IRQHandler", "usart2_rx_check", "hdma_usart2_rx"}
    excluded = {
        "UART3_Init",
        "USART3_IRQHandler",
        "usart3_rx_check",
        "huart3",
        "process_debug",
        "usart_process_debug",
        "adcCalibLim",
        "updateCurSpdLim",
        "PWM_Init",
        "PPM_Init",
        "Nunchuk_Init",
        "calcInputCmd",
        "saveConfig",
    }
    if required - symbols or excluded & symbols:
        raise RuntimeError(
            f"UART profile mismatch. Missing {sorted(required - symbols)}, "
            f"unexpected {sorted(excluded & symbols)}"
        )
    print("PASS AutoMo USART2 receiver linked, alternate command interfaces absent")


env.AddPostAction(  # noqa: F821
    "$BUILD_DIR/${PROGNAME}.elf",
    env.VerboseAction(check_image, "Checking USART2 firmware symbols"),  # noqa: F821
)
