import json
from time import sleep

def validate_calibration(calibration, channels, min_span, adc_max=4095):
    white, black = calibration["white"], calibration["black"]
    if len(channels) != 13 or list(calibration["channels"]) != list(channels):
        raise ValueError("Calibration must match all 13 configured channels")
    if len(white) != 13 or len(black) != 13 or not 0 < min_span <= adc_max:
        raise ValueError("Invalid calibration lengths or minimum span")
    for w, b in zip(white, black):
        if not 0 <= w < b <= adc_max or b - w < min_span:
            raise ValueError("Invalid black/white values or insufficient contrast")
    return calibration


def save_calibration(filename, calibration, channels, min_span, adc_max=4095):
    # Validate before opening the destination, then write the JSON file.
    validate_calibration(calibration, channels, min_span, adc_max)
    with open(filename, "w") as file:
        json.dump(calibration, file)


def load_calibration(filename, channels, min_span, adc_max=4095):
    # Read and validate; startup code reports errors or repeats calibration.
    with open(filename, "r") as file:
        calibration = json.load(file)
    validate_calibration(calibration, channels, min_span, adc_max)
    return calibration

def get_average(adcs, samples=100):

    totals = [0] * 13

    for sample in range(samples):
        for i in range(13):
            totals[i] += adcs[i].read()

    return [total / samples for total in totals]

def calibration_series(adcs, channels=None, min_span=10, filename="line_calibration.json", samples=100):
    if channels is None:
        channels = [1,2,3,4,5,6,7,8,9,10,11,12,13]

    input("Place all sensors over BLACK, then press Enter: ")
    black_averages = get_average(adcs, samples)
    print("Black averages:", black_averages)

    input("Place all sensors over WHITE, then press Enter: ")
    white_averages = get_average(adcs, samples)
    print("White averages:", white_averages)

    calibration = {
        "channels": channels,
        "black": list(black_averages),
        "white": list(white_averages),
    }
    save_calibration(filename, calibration, channels, min_span)
    calibration = load_calibration(filename, channels, min_span)
    print("calibration done")
    return calibration

# Usage in your startup code, AFTER measuring all channels on black, then white:
# from line_calibration import save_calibration, load_calibration
# channels = [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13]
# Reorder channels if your driver reads them in a different order.
# black_averages and white_averages each contain 13 measured numbers, ordered
# exactly like channels; they come from your captures, not from this helper.
# calibration = {
#     "channels": channels,
#     "black": list(black_averages),
#     "white": list(white_averages),
# }
# min_span = 10  # Example ADC-count threshold; choose for your contrast/noise.
# save_calibration("line_calibration.json", calibration, channels, min_span)
# At a later startup, reuse the file only if sensing conditions are unchanged:
# calibration = load_calibration("line_calibration.json", channels, min_span)
# white = calibration["white"]  # white[i] belongs to channels[i].
# black = calibration["black"]  # black[i] belongs to that same channels[i].
