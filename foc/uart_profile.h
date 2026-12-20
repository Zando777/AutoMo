// SPDX-License-Identifier: GPL-3.0-only
// Check the effective board configuration after the upstream header is parsed.
#if !defined(VARIANT_USART) || !defined(CONTROL_SERIAL_USART2) || CONTROL_SERIAL_USART2 != 0 || \
    !defined(FEEDBACK_SERIAL_USART2) || USART2_BAUD != 115200 || SERIAL_START_FRAME != 0xABCD || \
    INPUTS_NR != 1 || CTRL_TYP_SEL != FOC_CTRL || CTRL_MOD_REQ != SPD_MODE
#error AutoMo requires single-input USART2 at 115200 baud with feedback and FOC speed control
#endif
#if defined(DEBUG_SERIAL_PROTOCOL) || defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3) || \
    defined(FEEDBACK_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(DUAL_INPUTS) || \
    defined(SIDEBOARD_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART3) || defined(CONTROL_ADC) || \
    defined(CONTROL_PWM_LEFT) || defined(CONTROL_PWM_RIGHT) || defined(CONTROL_PPM_LEFT) || \
    defined(CONTROL_PPM_RIGHT) || defined(CONTROL_IBUS) || defined(CONTROL_NUNCHUK) || \
    defined(CONTROL_GAMETRAK) || defined(SUPPORT_BUTTONS_LEFT) || defined(SUPPORT_BUTTONS_RIGHT) || \
    defined(CRUISE_CONTROL_SUPPORT) || defined(AUTO_CALIBRATION_ENA)
#error Disable all extra inputs, calibration menus and debug protocols for AutoMo
#endif
