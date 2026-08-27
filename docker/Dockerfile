FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive

# 基本ツールのインストール
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    gcc-13 \
    g++-13 \
    git \
    ca-certificates \
    curl \
    wget \
    gnupg \
    lsb-release \
    software-properties-common \
    && rm -rf /var/lib/apt/lists/*

# 3. uv のインストール
COPY --from=ghcr.io/astral-sh/uv:latest /uv /uvx /bin/

# ビルドには GCC 13 を使用
ENV CC=gcc-13 \
    CXX=g++-13 \
    CXXFLAGS="-std=c++20"

WORKDIR /workspace