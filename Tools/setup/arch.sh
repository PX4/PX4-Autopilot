#! /usr/bin/env bash

## Bash script to setup PX4 development environment on Arch Linux.
## Tested on Arch 2023-03-01
##
## Installs:
## - Common dependencies and tools for nuttx
## - NuttX toolchain (omit with arg: --no-nuttx)
## - Simulation dependencies (omit with arg: --no-sim-tools)
## - Gazebo simulator (not by default, use --gazebo)
##

INSTALL_NUTTX="true"
INSTALL_SIM="true"
INSTALL_GAZEBO="false"

# Parse arguments
for arg in "$@"
do
	if [[ $arg == "--no-nuttx" ]]; then
		INSTALL_NUTTX="false"
	fi

	if [[ $arg == "--no-sim-tools" ]]; then
		INSTALL_SIM="false"
	fi

	if [[ $arg == "--gazebo" ]]; then
		INSTALL_GAZEBO="true"
	fi
done

# script directory
DIR=$(dirname $0)

# check requirements.txt exists (script not run in source tree)
REQUIREMENTS_FILE="requirements.txt"
if [[ ! -f "${DIR}/${REQUIREMENTS_FILE}" ]]; then
	echo "FAILED: ${REQUIREMENTS_FILE} needed in same directory as arch.sh (${DIR})."
	return 1
fi

echo
echo "Installing PX4 general dependencies"

sudo pacman -Sy --noconfirm --needed \
	base-devel \
	clang \
	cmake \
	cppcheck \
	doxygen \
	fuse2 \
	gdb \
	git \
	gnutls \
	nettle \
	ninja \
	python-pip \
	rsync \
	shellcheck \
	tar \
	unzip \
	wget \
	zip \
	;

# Python dependencies
# They go into a virtual environment in the source tree, leaving the system
# and user Python installs alone. CMake picks it up without activation. It
# sees the system site-packages, so pacman/AUR Python bindings stay importable.
echo "Installing PX4 Python3 dependencies"
# Outside a source tree (arch.sh downloaded on its own) it goes next to the script.
VENV_DIR="$(git -C "$DIR" rev-parse --show-toplevel 2>/dev/null || (cd "$DIR" && pwd))/.venv"
if [ ! -x "$VENV_DIR/bin/python" ]; then
	echo "Creating Python virtual environment at $VENV_DIR"
	python -m venv --system-site-packages "$VENV_DIR"
fi
"$VENV_DIR/bin/python" -m pip install -r "${DIR}/${REQUIREMENTS_FILE}"
if [[ -f "${DIR}/test-requirements.txt" ]]; then
	"$VENV_DIR/bin/python" -m pip install -r "${DIR}/test-requirements.txt"
fi

# NuttX toolchain (arm-none-eabi-gcc)
if [[ $INSTALL_NUTTX == "true" ]]; then
	echo
	echo "Installing NuttX dependencies"

	sudo pacman -S --noconfirm --needed \
		arm-none-eabi-gcc \
		arm-none-eabi-newlib \
		;

	if [ ! -z "$USER" ]; then
		# add user to dialout group (serial port access)
		sudo echo usermod -aG uucp $USER
	fi

	# don't run modem manager (interferes with PX4 serial port usage)
	sudo systemctl disable --now ModemManager
fi

# Simulation tools
if [[ $INSTALL_SIM == "true" ]]; then
	echo
	echo "Installing PX4 simulation dependencies"

	# SIH terrain elevation (GeoTIFF DEM) support
	sudo pacman -S --noconfirm --needed \
		libgeotiff \
		libtiff \
		proj \
		;

	# Gazebo setup
	if [[ $INSTALL_GAZEBO == "true" ]]; then
		echo
		echo "Installing gazebo and dependencies for PX4 gazebo simulation"

		# PX4 gazebo simulation dependencies
		sudo pacman -S --noconfirm --needed \
			dmidecode \
			eigen \
			hdf5 \
			opencv \
			protobuf \
			vtk \
			yay \
			;

		# enable multicore gazebo compilation
		sudo sed -i '/MAKEFLAGS=/c\MAKEFLAGS="-j4"' /etc/makepkg.conf

		# install gazebo from AUR
		yay -S gazebo --noconfirm

		if sudo dmidecode -t system | grep -q "Manufacturer: VMware, Inc." ; then
			# fix VMWare 3D graphics acceleration for gazebo
			exportline="export SVGA_VGPU10=0"

			if !grep -Fxq "$exportline" $HOME/.profile; then
				echo $exportline >> $HOME/.profile;
			fi
		fi
	fi
fi

if [[ $INSTALL_NUTTX == "true" ]]; then
	echo
	echo "Reboot or logout, login computer before attempting to flash NuttX targets"
fi

echo
echo "Python dependencies were installed into a virtual environment at:"
echo "    $VENV_DIR"
echo "The build finds it on its own. To run PX4 Python scripts directly, activate it first (in each new terminal):"
echo "    source $VENV_DIR/bin/activate"
