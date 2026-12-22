# Switchback

> [!WARNING]
> **Experimental. Do not install it in a car.** Nothing here has run on a real device or in a car.
> With autospeed on, do not count on EyeSight's automatic emergency braking.

A personal fork of [openpilot](https://github.com/commaai/openpilot) 1.0 for the comma 3 in a 2019 Subaru Crosstrek, with openpilot's gas and brake control ("autospeed") as an option that is off by default.

It is not openpilot, and it is not made, supported or endorsed by comma.ai. It changes the safety code in `opendbc/safety/`, so [comma's rules for forks](docs/SAFETY.md) don't allow it to use the openpilot name.

- Status and plan: [docs/COMMA3_CROSSTREK_PORT.md](docs/COMMA3_CROSSTREK_PORT.md)
- Steering only, with comma's safety code unmodified: branch `comma3-crosstrek-1.0`

## Credits

- [comma.ai](https://github.com/commaai) for openpilot, opendbc and panda
- [mpurnell1](https://github.com/mpurnell1/opendbc) and contributors for Subaru longitudinal control
- [StarPilot](https://github.com/firestar5683/StarPilot) for comma 3 support

All under the MIT license, see [LICENSE](LICENSE). This is alpha quality software for research purposes only. It comes without any warranty, and you are responsible for complying with local laws.
