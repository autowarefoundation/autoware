# Ansible Collection - autoware.dev_env

This collection contains the playbooks to set up the development environment for Autoware.

## Set up a development environment

### Ansible installation

```bash
# Remove apt installed ansible (In Ubuntu 22.04, ansible the version is old)
sudo apt-get purge ansible

# Install pipx
sudo apt-get -y update
sudo apt-get -y install pipx

# Add pipx to the system PATH
python3 -m pipx ensurepath

# Install ansible
pipx install --include-deps --force "ansible==10.*"
```

### Install ansible collections

This step should be repeated when a new playbook is added.

```bash
cd ~/autoware # The root directory of the cloned repository
ansible-galaxy collection install -f -r "ansible-galaxy-requirements.yaml"
```

### Ubuntu 26.04 preview

On Ubuntu 26.04, the playbook selects ROS 2 Lyrical. If the [Agnocast package repository](https://ppa.launchpadcontent.net/t4-system-software/agnocast/ubuntu/dists/) has no Ubuntu 26.04 release, the playbook stops before it changes the host. This applies to the default installation and the `core`, `universe` and `agnocast` tags.

To install the Core development tools without the Agnocast heaphook library and kernel module, run this command.

```bash
ansible-playbook autoware.dev_env.install_dev_env --tags core --skip-tags agnocast --ask-become-pass
```

Autoware has no Lyrical lockfile yet. Leave `use_locked_versions` off.
