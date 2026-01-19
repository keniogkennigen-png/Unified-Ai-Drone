"""
OmniDrone-AI Setup
==================

Package setup configuration for the OmniDrone-AI framework.
"""

from setuptools import setup, find_packages

setup(
    name="omnidrone-ai",
    version="1.0.0",
    author="MiniMax Agent",
    description="Unified autonomous drone framework integrating multiple open-source firmwares with AI capabilities",
    long_description=open("README.md").read() if "README.md" in __import__("os").listdir(".") else "",
    long_description_content_type="text/markdown",
    url="https://github.com/example/omnidrone-ai",
    packages=find_packages(where="."),
    package_dir={"": "."},
    python_requires=">=3.9",
    install_requires=[
        "numpy>=1.21.0",
        "opencv-python>=4.5.0",
        "pyserial>=3.5.0",
    ],
    extras_require={
        "pymavlink": ["pymavlink>=2.4.0"],
        "ai": [
            "ultralytics>=8.0.0",
            "torch>=1.9.0",
        ],
        "depth": ["pyrealsense2"],
        "dev": [
            "pytest>=7.0.0",
            "pytest-asyncio>=0.20.0",
            "pytest-cov>=4.0.0",
            "black>=23.0.0",
            "flake8>=6.0.0",
        ],
        "simulation": [
            "mavsdk>=0.40.0",
        ],
    },
    entry_points={
        "console_scripts": [
            "omnidrone-cli=omnidrone_ai.cli:main",
        ],
    },
    classifiers=[
        "Development Status :: 4 - Beta",
        "Intended Audience :: Developers",
        "Intended Audience :: Science/Research",
        "Topic :: Scientific/Engineering :: Artificial Intelligence",
        "Topic :: Scientific/Engineering :: Robotics",
        "Topic :: System :: Hardware :: Drone",
        "Programming Language :: Python :: 3.9",
        "Programming Language :: Python :: 3.10",
        "Programming Language :: Python :: 3.11",
        "License :: OSI Approved :: MIT License",
    ],
    license="MIT",
    keywords="drone, uav, autonomous, mavlink, px4, ardupilot, computer-vision, robotics",
)
