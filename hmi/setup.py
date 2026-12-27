from pathlib import Path

from setuptools import find_packages, setup

package_name = "hmi"

package_share = Path("share", package_name)

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages("src"),
    package_dir={"": "src"},
    data_files=[
        (
            Path("share", "ament_index", "resource_index", "packages").as_posix(),
            [Path("resource", package_name).as_posix()],
        ),
        (package_share.as_posix(), ["package.xml"]),
        ((package_share / "data").as_posix(), sorted(path.as_posix() for path in Path("data").iterdir())),
    ],
    entry_points={
        "console_scripts": [
            "conversation_playback = hmi.nodes.conversation_playback:main",
            "dragonfly_restart_mock = hmi.nodes.dragonfly_restart_mock:main",
            "multi_client = hmi.nodes.multi_client:main",
            "noop_server = hmi.nodes.noop_server:main",
            "qr_code_decoder = hmi.nodes.qr_code_decoder:main",
            "random_answerer = hmi.nodes.random_answerer:main",
            "string_topic_answerer = hmi.nodes.string_topic_answerer:main",
            "test_query = hmi.nodes.test_query:main",
        ]
    },
    python_requires=">=3.8",
    install_requires=["setuptools"],
    zip_safe=True,
    author="Ramon Wijnands",
    author_email="rayman747@hotmail.com",
    maintainer="Matthijs van der Burgh",
    maintainer_email="MatthijsBurgh@outlook.com",
    description="Human-Machine interaction functionalities",
    license="BSD",
    extras_require={"test": ["pytest"]},
)
