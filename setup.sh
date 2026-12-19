#!/bin/sh

sudo apt update

# --- Basic programs

sudo apt update
sudo apt install python3 python3-pip python3-venv git gh

# Vscode
sudo apt install wget gpg
wget -qO- https://packages.microsoft.com/keys/microsoft.asc | sudo gpg --dearmor -o /usr/share/keyrings/microsoft.gpg
sudo tee /etc/apt/sources.list.d/vscode.sources > /dev/null << 'EOF'
Types: deb
URIs: https://packages.microsoft.com/repos/code
Suites: stable
Components: main
Architectures: amd64,arm64
Signed-By: /usr/share/keyrings/microsoft.gpg
EOF
sudo apt update
sudo apt install code

# --- Git config

git config --global user.name "Mattia Massarenti"
git config --global user.email "mattia.mas2003@gmail.com"
git config --global core.editor code
gh auth login

# --- Wezterm

curl -fsSL https://apt.fury.io/wez/gpg.key | sudo gpg --yes --dearmor -o /usr/share/keyrings/wezterm-fury.gpg
printf '%s\n' 'Types: deb' 'URIs: https://apt.fury.io/wez/' 'Suites: *' 'Components: *' 'Signed-By: /usr/share/keyrings/wezterm-fury.gpg' | sudo tee /etc/apt/sources.list.d/wezterm.sources
sudo chmod 644 /usr/share/keyrings/wezterm-fury.gpg
sudo apt update

sudo apt install wezterm

cp ./.wezterm.lua $HOME

# --- Tmux

sudo apt update
sudo apt install tmux

cp ./.tmux.conf $HOME

# --- Grub theme

sudo ./grub-sleek-theme/install.sh