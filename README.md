# Node-RED SmartCharge Monitor

**Node-RED custom node for monitoring and optimizing battery charging. Charge your bike and power bank up to 85%.**  
This node aims to bring **smart charging capabilities** to **non-smart lithium-based battery devices** that typically lack such features, including electrical bikes, scooters, drones, power tools, vacuum cleaners, wireless mice, gaming controllers, portable speakers, power banks, and more. While many phones and laptops now have built-in battery management systems, this node fills the gap for other devices by detecting the **exponential decay of the saturation stage** in the charging cycle through real-time monitoring of power consumption.

The idea is to prevent overcharging, extend battery life, and minimize energy waste.

> For more information on charging cycles, refer to [Battery University](https://batteryuniversity.com/article/bu-409-charging-lithium-ion).

**Requirements:** A connected power plug with power reading capability.  
**Tested With:** Primarily tested with the [Meross smart plug](https://flows.nodered.org/node/node-red-contrib-meross) (MSS310 / MSS315), but should be compatible with other smart plugs that support power monitoring.

> ⚠️ Multi-cell batteries (e.g., those in electric bikes, scooters, and drones) should still be fully charged every few weeks or months to ensure proper cell balancing by the <span title="Battery Management System">BMS</span>.

## 📦 Installation

To install the node, use the following command in your Node-RED user directory (typically `~/.node-red`):

```sh
npm install @bendenoz/node-red-smartcharge-monitor
```

## Usage

1. Drag the `smartcharge-monitor` node into your Node-RED flow.
2. Configure the node with the desired parameters, such as cutoff charge percentage.
3. Set up an inject timer at 20-second intervals to retrieve the power from your charger, and feed numerical power in **Watts (`>= 0`)** into the node's input. If your smart plug reports milliwatts (such as Meross), divide by `1000` first (see `examples/Meross.json`). Sending `0 W` signals Stop and resets the cycle on the next reading `> 0`.
4. Connect the third output of the node to the OFF command of your connected power plug.
5. Optionally use the first and second outputs to plot the charging power and rate of change for a detailed view of the charging process.

![Charge Graph](https://raw.githubusercontent.com/bendenoz/node-red-contrib-smartcharge-monitor/main/images/graph.png)

## 📊 Example Flow

Below is an example flow demonstrating how to integrate the smartcharge-monitor node:

![Example Flow](https://raw.githubusercontent.com/bendenoz/node-red-contrib-smartcharge-monitor/main/images/example-flow.png)

## Configuration

- **Target charge (`cutoff`)**: The target charge percentage to stop charging (default `85%`; valid range `(Peak Charge, 100]`). You can go down to `~82–83%`, though tight cutoffs are more sensitive to load fluctuations.
- **Charger Efficiency** *(under **Show Advanced Settings**)*: Specifies the efficiency of the charger (default `0.72`; valid range `(0, 1]`). Used only to estimate total delivered `Wh` in the node status.
- **Peak Charge** *(under **Show Advanced Settings**)*: Defines the battery state of charge where the constant-voltage (CV) exponential decay phase begins (default `80%`; valid range `[0, 100)` and `< cutoff`).
- **Power Uncertainty (`pwrStdev`)** *(under **Show Advanced Settings**)*: Expected power reading noise standard deviation in Watts (default `0.15 W`; valid range `(0, 1000000]`). Suited for `2–100 W` smart plugs; increase for high-wattage chargers with coarse reporting jitter.

## How It Works

The `smartcharge-monitor` node uses a **2-mode Interacting Multiple Model (IMM) Kalman filter** (combining a steady-state slow mode and a transition fast mode with continuous-time Markov mixing) to track both charging power and the exponential decay rate during the constant-voltage saturation phase.

Once statistically significant decay is confirmed via a **one-sided Wald test** (`k_Z >= 3` across consecutive measurements) and smoothed power drops below the target fraction of the active charging plateau, the node waits for a **2-second OFF debounce delay** (cancelled if `0 W` arrives during that window). If charging has not stopped, it emits optimistic `0` payloads on Outputs 1 (`topic: "value"`) and 2 (`topic: "rate"`), emits a single-shot `false` OFF trigger on Output 3, and latches until the plug reports `0 W`.

> 💡 For devices running an operating system (smartphones, tablets, smartwatches), turning the device off while charging is recommended so OS wake-ups and thermal throttling do not interfere with wall-power readings.

## Contributing

Contributions are welcome! Please open an issue or submit a pull request on [GitHub](https://github.com/bendenoz/node-red-contrib-smartcharge-monitor).

### Contributing a Charger Trace

Real-world `timestamp,value` CSV traces (Unix timestamp in milliseconds, power in Watts) help validate and tune detection across chargers:

1. Create a `.csv` file with the header row `timestamp,value`, then tap your Watt input before `smartcharge-monitor` into a `function` + `file` node appending `` `${Date.now()},${msg.payload}` `` lines (starting and ending with `0 W`).
2. Open a GitHub Issue attaching the CSV along with your charger rating (W), smart plug model and polling interval, configured `cutoff`, and (if available) actual device/BMS SoC `%` when OFF triggered.

## License

This project is licensed under the MIT License.
