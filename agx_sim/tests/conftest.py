def pytest_addoption(parser):
    parser.addoption(
        "--dds",
        action="store_true",
        help="Run the DDS integration test using the local Humble Docker image.",
    )
