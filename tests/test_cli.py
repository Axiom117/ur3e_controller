from pathlib import Path

from ur3e_controller.cli import main


ROOT = Path(__file__).parents[1]


def test_validate_script_opens_no_connection(capsys) -> None:
    assert main(["validate-script", str(ROOT / "scripts" / "dry_run.example.yaml")]) == 0
    assert "no robot connection opened" in capsys.readouterr().out


def test_mock_cli_executes_example() -> None:
    assert main(["--config", str(ROOT / "configs" / "ur3e.example.yaml"),
                 "run-script", str(ROOT / "scripts" / "dry_run.example.yaml")]) == 0
