"""Interface de linha de comandos do Lab 3."""

import argparse
import runpy
import sys


BENCHMARKS = {
    "core": ("sensors", {"final": "evaluate_final", "cube": "evaluate_cube_calibration",
                         "check": "check_imu_csv", "spectral": "evaluate_spectral_filtering"}),
    "offline": ("offline", {"trajectory": None}),
}
COMMANDS = {
    "acquire": "src.acquire", "calibrate": "src.calibrate",
}
STUDIES_WITHOUT_OPTIONS = {"cube"}


def main():
    """Encaminha a linha de comandos para src ou para a validação escolhida."""
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for name in COMMANDS:
        commands.add_parser(name, add_help=False)
    task = commands.add_parser("task", add_help=False)
    task.add_argument("number", choices=list("23456"))
    evaluate = commands.add_parser("evaluate")
    domains = evaluate.add_subparsers(dest="domain", required=True)
    help_by_domain = {}
    for name, (_, studies) in BENCHMARKS.items():
        help_by_domain[name] = domains.add_parser(
            name, add_help=False, help=", ".join(studies),
            description=f"Estudos disponíveis: {', '.join(studies)}. O primeiro é o padrão.",
        )

    # Aqui só escolhemos o comando. As opções específicas seguem para o
    # módulo que as interpreta, incluindo a ajuda desse comando.
    args, extra = parser.parse_known_args()
    if args.command == "task":
        # Com um CSV analisamos uma gravação individual; sem CSV,
        # repetimos as experiências previstas para essa tarefa.
        if args.number != "2" and extra and not extra[0].startswith("-"):
            module = "src.tasks"
        else:
            module = "validation.sensors.evaluate_final"
        extra = ["--task", args.number, *extra]
    elif args.command == "evaluate":
        if extra in (["-h"], ["--help"]):
            help_by_domain[args.domain].print_help()
            return
        package, studies = BENCHMARKS[args.domain]
        study = next(iter(studies))
        if extra and not extra[0].startswith("-"):
            study, *extra = extra
            if study not in studies:
                evaluate.error(f"estudo desconhecido: {study}. Opções: {', '.join(studies)}")
        if study == "trajectory":
            # A reconstrução pertence à Task 6 e usa a mesma entrada da
            # avaliação final, com a opção que executa apenas as trajetórias.
            module = "validation.sensors.evaluate_final"
            extra = ["--trajectory-only", *extra]
        else:
            module = f"validation.{package}.{studies[study]}"
        if study in STUDIES_WITHOUT_OPTIONS:
            argparse.ArgumentParser(prog=f"lab.py evaluate {args.domain} {study}").parse_args(extra)
    else:
        module = COMMANDS[args.command]

    original = sys.argv
    try:
        sys.argv = [f"lab.py {args.command}", *extra]
        # Carregar o módulo neste ponto mantém as dependências da operação
        # escolhida fora da interface geral até serem necessárias.
        runpy.run_module(module, run_name="__main__")
    finally:
        sys.argv = original


if __name__ == "__main__":
    main()
