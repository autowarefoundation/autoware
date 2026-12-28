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

On Ubuntu 26.04, the playbook selects ROS 2 Lyrical. Run this command to install the Core development tools with Agnocast.

```bash
ansible-playbook autoware.dev_env.install_dev_env --tags core --ask-become-pass
```

The [Agnocast role](roles/agnocast/README.md) installs the heaphook library and kernel module. If you run the playbook in a container, it installs only the library. Install the matching kernel module on the host.

Before you preload the heaphook, build and source your workspace. The [Agnocast source packages](../repositories/autoware.repos) provide `libagnocast.so`.

The default installation and the `core`, `universe` and `agnocast` tags check the [Agnocast repository](https://ppa.launchpadcontent.net/t4-system-software/agnocast/ubuntu/dists/) before changing the host. If the repository has no Ubuntu 26.04 release, the playbook stops. To install the other tools without Agnocast, add `--skip-tags agnocast`.

Autoware has no Lyrical lockfile yet. Leave `use_locked_versions` off.
