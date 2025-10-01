from EncoderTuning import EncoderTuning

if __name__ == "__main__":
    # Example usage
    controller = a1.Controller.connect_usb()  # Replace with actual controller initialization
    axes = ['X', 'Y']  # Replace with actual axes names

    encoder_tuning = EncoderTuning(controller, axes)
    encoder_tuning.test()

